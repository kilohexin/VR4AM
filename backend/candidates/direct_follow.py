"""Pure fixed-origin planning. No SDK, transport or simulator imports."""
import math
import numpy as np

from app.control.finite_position_types import SWEEP_INPUT_LIMITS
from app.control.docker_grasp_session import SWEEP_TARGET_DELTA_M
from candidates.follow import GripEndpoint
from candidates.field_glide import ReleasePlanner
from candidates.chase200 import FRESH, MAX_LEAD, SLOT, Proposal, SpatialChase


class FixedEndpoint(GripEndpoint):
    """Only Grip down sets the polar origin. Reversals affect braking, not origin."""
    def reset(self):
        super().reset()
        self.origin = None
        self.edge = None
        self.retreating = False

    def advance(self, workspace, actual, previous_goal, hand):
        if self.origin is None:
            if any(hand):
                raise ValueError('grip_zero_required')
            self.origin = tuple(actual)
        # Keep excursion detection for the one-slot braking budget only.
        # Only discard pressure beyond the reachable edge. Neither the
        # measured arm position nor a brake waypoint becomes the origin.
        anchor,zero=self.edge or (self.origin,(0.,)*3)
        goal=workspace.advance(anchor,zero,hand)
        if hasattr(workspace,'clearance') and workspace.clearance(goal)<=1e-9:
            self.edge=(tuple(goal),tuple(hand))
        radius = math.hypot(*actual[:2])
        gap = (workspace.heading(goal)-workspace.heading(actual),
               math.hypot(*goal[:2])-radius, goal[2]-actual[2])
        self.rebased = tuple(i for i, axis in enumerate(self.axes)
                             if axis.step(hand[i], radius if i==0 else 1.) * gap[i] < 0)
        self.retreating = (0 in self.rebased or
                           self.retreating and (hand[0]-self.last[0])*gap[0]<0)
        self.last = tuple(hand)
        return goal


class FixedPlanner(ReleasePlanner):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.endpoint = FixedEndpoint()

    def _solve(self, p, q, length):
        # Only pure J1 may use the extended arc. Retain the checked short
        # multi-axis branch and both path checks for reach/height offsets.
        cross = math.hypot(math.hypot(*p[:2])-math.hypot(*self.goal[:2]),
                           p[2]-self.goal[2])
        if cross <= 1e-8:
            return super()._solve(p,q,length)
        return SpatialChase._solve(self,p,q,min(length,.060))

    def plan(self, now, stamp, actual, target, rate, **kwargs):
        # A real reversal can start while the fixed endpoint is still ahead.
        # Do not reaccelerate toward it during the operator's return stroke.
        if self.endpoint.retreating:
            self.brake_until = now+SLOT
        return super().plan(now,stamp,actual,target,rate,**kwargs)

    def resume(self, t, p, hand):
        # Called only after GripSync proves continuity. Discard old trend,
        # not the original reference or the new absolute relative sample.
        origin,edge = self.endpoint.origin,self.endpoint.edge
        last_slot = self.last_slot
        if origin is None:
            raise ValueError('missing_origin')
        self.release()
        self.last_slot = last_slot
        self.endpoint.origin,self.endpoint.edge = origin,edge
        if (not self.w.contains_feedback(p) or not math.isfinite(t)
                or not all(math.isfinite(x) and abs(x)<=lim
                           for x,lim in zip(hand,SWEEP_INPUT_LIMITS,strict=True))):
            raise ValueError('invalid_grip_sample')
        self.endpoint.last = tuple(hand)
        for axis, value in zip(self.endpoint.axes, hand, strict=True):
            axis.extreme = value
        self.goal = self.endpoint.advance(self.w,p,origin,hand)
        self.history.observe(t,self.w.heading(self.goal),math.hypot(*p[:2]),False)
        self.latest = t


class DirectYaw(FixedPlanner):
    """Direct latest goal, saturated only at the validated travel envelope."""
    def waypoint(self,delta,r,v):
        return delta

    def plan(self,now,stamp,actual,target,rate,*,slot_time=None):
        slot=now if slot_time is None else slot_time
        if (self.latest is None or not 0<=now-self.latest<FRESH or not 0<=now-stamp<FRESH
                or not stamp<=slot<=now or slot-self.last_slot<SLOT-1e-9):
            return None
        q,prior,v=(np.asarray(x,dtype=float) for x in (actual,target,rate))
        if not (self._valid(q) and self._valid(prior) and v.shape==(6,) and np.isfinite(v).all()):
            raise ValueError('telemetry')
        p=self._xyz(q)
        r=math.hypot(*p[:2])
        if (not self.w.contains_feedback(p) or r<=0 or abs(p[2]-self.goal[2])>1e-8
                or abs(r-math.hypot(*self.goal[:2]))>1e-8):
            raise ValueError('pure_yaw_required')
        delta=self.w.heading(self.goal)-self.w.heading(p)
        delta=self.waypoint(delta,r,v[0])
        if abs(delta)*r<SWEEP_TARGET_DELTA_M:
            return None
        self.last_slot=slot
        # The actual pose and controller setpoint must both admit the arc.
        # Never send a waypoint moving away from the goal to satisfy a limit.
        low,high=sorted((q[0],q[0]+delta))
        for x in (q,prior):
            limit=min(self.j1_limit_rad,MAX_LEAD/math.hypot(*self._xyz(x)[:2]))
            low,high=max(low,x[0]-limit),min(high,x[0]+limit)
        if low>high:
            return None
        end=q.copy()
        end[0]=high if delta>0 else low
        if not self._path(q,prior,end):
            return None
        return Proposal(tuple(map(float,end)),r*abs(end[0]-q[0]),
                        math.dist(p,self._xyz(end)),abs(delta)*r,
                        math.copysign(r,delta)*v[0],False)


class TurnBrakeYaw(DirectYaw):
    """Brake only while the hand is moving back toward the actual pose.

    No knowledge of when a hold will end. Both steady pursuit and the return
    stroke after the endpoint crosses the arm retain direct dispatch.
    """

    def waypoint(self,delta,r,v):
        if not self.endpoint.retreating or v*delta<0:
            return delta
        return math.copysign(min(abs(delta),v*v/(2*self.acceleration)),delta)
