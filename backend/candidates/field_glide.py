"""Offline site geometry for V1.1. No network, SDK, dispatch, or configuration writes."""
import math
from contextlib import contextmanager
import numpy as np
from scipy.spatial.transform import Rotation
from app.control.docker_grasp_session import ARRIVAL_RAD, TOP_MARGIN_M
from app.control.real_arm_sweep import SiteArmSweepWorkspace
from candidates.v11_brake import SprintChase
from app.control.ar60 import smoothstep

# Retained for the pre-release geometry fixtures and archived Docker drivers.
SITE_J1_CAP=.31
_CORNERS=((np.arange(32)[:,None]<<1) & (1<<np.arange(6)))!=0


def sweep_only(arc,transverse,recent):
    # Mixed-axis hand movement takes precedence. Do not discard an endpoint
    # offset from earlier motion or use it to extend the other axes.
    return (arc>.025 and (transverse<1e-8 or
            (arc>.130 and recent is not None and recent<=.004 and
             transverse<=min(.080,.20*arc))))


class SiteFrame:
    """The measured site frame need not coincide with the simulator frame."""
    def __init__(self,workspace):
        if not isinstance(workspace,SiteArmSweepWorkspace):
            raise ValueError("site_frame_required")
        self.site=workspace

    def point(self,heading,radius,z):
        local=self.site.sector.point(heading,radius,z)
        return tuple(self.site.frame.apply(local))

    def heading(self,p):
        return self.site.heading(p)

    def advance(self,*args):
        return self.site.advance(*args)

    def next_target(self,*args):
        return self.site.next_target(*args)

    def clearance(self,p):
        return self.site.clearance(p)

    def contains_feedback(self,p):
        return self.site.contains_feedback(p)

    def clear_at_least(self,points,threshold):
        # Keep every angular extremum and the original site and sector tests.
        site=self.site
        local=site.inverse_frame.apply(points)
        for p,x in zip(points,local,strict=True):
            clearance=min(site.sector.clearance(x),*(min(v-lo,hi-v) for v,lo,hi in
                zip(p,site._command_lower,site._command_upper,strict=True)))
            if abs(clearance-threshold)<1e-12:
                clearance=site.clearance(p)
            if not clearance>=threshold:
                return False
        return True


class FieldPlanner(SprintChase):
    """Extended arcs are restricted to checked J1 rotation in the site frame."""
    @property
    def j1_limit_rad(self):
        return SITE_J1_CAP

    def __init__(self,settings,model,workspace,orientation,*,acceleration):
        super().__init__(settings,model,SiteFrame(workspace),orientation,acceleration=acceleration)
        self._points=None

    @contextmanager
    def slot_poses(self):
        # This scope contains no await and never retains controller data.
        if self._points is not None:
            raise RuntimeError('nested_field_slot')
        self._points={}
        try:
            yield self._forward
        finally:
            self._points=None

    def plan(self,now,stamp,actual,target,rate,*,slot_time=None):
        # Only pure FK for identical joints within one synchronous calculation.
        # Never carry a feedback sample or a path decision to a later slot.
        if self._points is not None:
            return super().plan(now,stamp,actual,target,rate,slot_time=slot_time)
        with self.slot_poses():
            return super().plan(now,stamp,actual,target,rate,slot_time=slot_time)

    def _forward(self,q):
        if self._points is None:
            return self.model.forward(q)
        key=tuple(q)
        if key not in self._points:
            self._points[key]=self.model.forward(q)
        return self._points[key]

    def _xyz(self,q):
        return self._forward(q)[0]

    def _poses_ok(self,poses):
        # Apply the same rotations in one call, then check in path order.
        # At numerical boundaries defer to the original scalar predicate.
        samples=list(poses)
        points,quats=zip(*samples)
        site=self.w.site
        local=site.inverse_frame.apply(points)
        yaw=np.zeros((len(points),3))
        yaw[:,2]=[site.sector.heading(x) for x in local]
        expected=Rotation.from_rotvec(yaw)*self.reference
        errors=(expected.inv()*Rotation.from_quat(quats)).magnitude()
        for p,x,error in zip(points,local,errors,strict=True):
            margin=site.sector.clearance(x)+TOP_MARGIN_M
            if abs(margin)<1e-12 or abs(error-ARRIVAL_RAD)<1e-12:
                return super()._poses_ok(samples)
            if not site._inside_box(p,site.lower,site.upper) or not margin>=0:
                self.reason='path_workspace'
                return False
            if not error<=ARRIVAL_RAD:
                self.reason='path_orientation'
                return False
        return True

    def extended_arc(self,actual,target,end):
        a,b,c=(np.asarray(x,dtype=float) for x in (actual,target,end))
        if not all(self._valid(x) for x in (a,b,c)):
            return False
        if np.max(abs(a[1:]-c[1:]))>1e-8 or np.max(abs(b[1:]-a[1:]))>.010:
            return False
        # At the same J1 angle, independently bound the controller's other
        # five joints in tool space. No non-J1 goal is added to a fast arc.
        aligned=b.copy()
        aligned[0]=a[0]
        if math.dist(self._xyz(a),self._xyz(aligned))>.005:
            return False
        for q in (a,b):
            delta=c[0]-q[0]
            p=self._xyz(q)
            r=math.hypot(*p[:2])
            if abs(delta)>self.j1_limit_rad+1e-10 or r*abs(delta)>.2000001:
                return False
            # For a J1 arc at fixed height all extrema of the horizontal box
            # occur at the endpoints or a crossed multiple of pi/2.
            start=math.atan2(p[1],p[0])
            lo,hi=sorted((start,start+delta))
            quarter=math.pi/2
            angles=[lo,hi]+[i*quarter for i in range(math.ceil(lo/quarter),math.floor(hi/quarter)+1)]
            if any(self.w.clearance((r*math.cos(t),r*math.sin(t),p[2])) < -1e-9 for t in angles):
                return False
        if not super()._path(a,b,c):
            return False
        # Check combinations of leading/trailing J2-J6, including independent
        # axes, against the entire J1 arc, not only a synchronous interpolation.
        if np.array_equal(a[1:],b[1:]):
            return True
        from app.digital_twin.docker_kinematics import nominal_forward_batch
        corners=np.where(_CORNERS,a,b)
        corners[:,0]=a[0]
        extrema=[]
        for point,_ in nominal_forward_batch(corners,self.model.tool):
            r=math.hypot(*point[:2])
            start=math.atan2(point[1],point[0])
            lo,hi=sorted((start+min(a[0],b[0],c[0])-a[0],start+max(a[0],b[0],c[0])-a[0]))
            angles=[lo,hi]+[i*quarter for i in range(math.ceil(lo/quarter),math.floor(hi/quarter)+1)]
            extrema.extend((r*math.cos(t),r*math.sin(t),point[2]) for t in angles)
        return self.w.clear_at_least(extrema,.001)

    def _solve(self,p,q,length):
        end=super()._solve(p,q,min(length,self.j1_limit_rad*math.hypot(*p[:2])))
        if end is None:
            return None
        if np.max(abs(end[1:]-q[1:]))>1e-8:
            return None
        return end

    def _path(self,q,target,end):
        # Reject an invalid proposed arc before consuming the reversal. The
        # planner can then try a shorter solution within the original slot.
        finish=self._xyz(end)
        large=any(np.max(abs(end-x))>.10 or
                  math.dist(self._xyz(x),finish)>.060 for x in (q,target))
        if large:
            return self.extended_arc(q,target,end)
        return super()._path(q,target,end)


class ReleasePlanner(FieldPlanner):
    """V1.1: keep the 200 mm arc check in addition to the angular bound."""
    j1_limit_rad = .50

    def sweep_horizon(self,budget,gap,closing,sustained):
        # The preceding stages already taper the boost toward 160 mm.
        # Fade the extra sprint trim over twice its maximum cut (14 mm).
        # This cannot create a longer target than the current budget, carry
        # motion into a reversal, or turn a short approach into a cruise.
        if budget<=.160:
            return budget
        trimmed=super().sweep_horizon(budget,gap,closing,sustained)
        # Limit the cut itself. Multiplying an already clipped cut by a
        # weight can make the output decrease as the offered budget grows.
        # The bound has maximum slope 0.75, so the lower envelope increases.
        max_cut=.014*smoothstep((budget-.160)/.028)
        return min(budget,max(trimmed,budget-max_cut))
