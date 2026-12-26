"""Independent AR200 sweep transport adapter, previewed only, never auto-selected."""
from collections import deque
import math

from app.control.ar60_smooth import SmoothSweepSession
from app.control.finite_position_types import INPUT_NS, SWEEP_INPUT_LIMITS
from app.schemas.messages import Pose
from candidates.field_glide import ReleasePlanner, sweep_only
from candidates.field_recovery import RECOVERY_RAD, recovery_error
from app.control.docker_grasp_session import ARRIVAL_RAD


class FieldGlideSession(SmoothSweepSession):
    lead_profile='v11-glide-j1-sprint-050'
    planner_class=ReleasePlanner

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self._frames=deque(maxlen=32)
        self._cross=deque(maxlen=32)
        self._glide=None
        self._arc=False
        self._arc_goal=None
        self._correcting_gap=False

    def inherit_grasp_after_verified_stop(self,previous,*,boundary=False):
        super().inherit_grasp_after_verified_stop(previous,boundary=boundary)
        if not boundary and previous.short_input_gap:
            error=recovery_error(self,self.adapter._snapshot)
            if not error<=RECOVERY_RAD:
                raise ValueError('grasp_recovery_pose_unverified')
            self._correcting_gap=error>ARRIVAL_RAD

    def _start_limit(self,intent):
        if self._correcting_gap and intent.sweep is not None and not intent.spin and intent.grasp_pose is None:
            return RECOVERY_RAD
        return ARRIVAL_RAD

    def offer(self,item):
        new=self.gate.released
        super().offer(item)
        if new or self.gate.released or item.sweep is None or item.spin:
            self._frames.clear()
            self._cross.clear()
            self._glide=None
            self._arc=False
            self._arc_goal=None
        if item.sweep is not None and not item.spin and not self.gate.released:
            self._frames.append(item)

    def sweep_aim(self,w,sample,goal,previous):
        # Keep the field controller, the calibrated tool and absolute site box.
        p=sample.actual_tcp.p
        if self._glide is None:
            center=w.frame.apply(w.sector.point(0.,math.hypot(*p[:2]),p[2]))
            self._glide=self.planner_class(self.adapter.settings,self.adapter.position_model,
                w,self.orientation_at(self.grasp_pose,center),acceleration=self.sweep_acceleration)
        plan=self._glide
        while self._frames:
            frame=self._frames.popleft()
            t=frame.received_ns/1e9
            if ((plan.latest is None and any(frame.sweep)) or
                    (plan.latest is not None and not 0<t-plan.latest<INPUT_NS/1e9)):
                self._arc=False
                self.tracking=False
                self.reason='position_input_expired'
                return previous
            hand=tuple(max(-limit,min(limit,x*self.sweep_scale))
                       for x,limit in zip(frame.sweep,SWEEP_INPUT_LIMITS,strict=True))
            plan.observe(t,p,hand)
            self._cross.append((t,*hand[1:]))
            while len(self._cross)>1 and self._cross[1][0]<=t-.12:
                self._cross.popleft()
        if plan.goal is None or not self._current_grip():
            self._arc=False
            return previous
        # Only the analytically verifiable yaw-only case may exceed 60 mm.
        # Keep small transverse debts in the endpoint while making a long
        # yaw-only sweep. Reconcile them as soon as the lateral gap closes.
        transverse=math.hypot(math.hypot(*p[:2])-math.hypot(*plan.goal[:2]),p[2]-plan.goal[2])
        turn=w.heading(plan.goal)-w.heading(p)
        arc=abs(turn)*math.hypot(*p[:2])
        recent=None
        if self._cross and self._cross[-1][0]-self._cross[0][0]>=.10:
            recent=max(math.dist(x[1:],self._cross[-1][1:]) for x in self._cross)
        if self._correcting_gap and recovery_error(self,sample)<=ARRIVAL_RAD:
            self._correcting_gap=False
        self._arc=not self._correcting_gap and w.clearance(p)>=0 and sweep_only(arc,transverse,recent)
        if self._arc:
            self._arc_goal=w.advance(p,(0.,0.,0.),(turn,0.,0.))
            self._arc=abs(w.heading(self._arc_goal)-w.heading(plan.goal))<1e-6
        if not self._arc:
            plan.turn_pending=False
            plan.turn_axes.clear()
            plan.anchor=type(plan.anchor)()
            return super().sweep_aim(w,sample,plan.goal,previous)
        self.brake_ns=self.brake_point=None
        self.carry=0
        self.aim_kind="glide"
        return self._arc_goal

    def tracking_lead(self,workspace,goal,actual):
        if self._arc and self._current_grip():
            return .200
        return super().tracking_lead(workspace,goal,actual)

    def next_command(self,w,goal,orientation,sample):
        return self.next_command_at_slot(w,goal,orientation,sample,None)

    def next_command_at_slot(self,w,goal,orientation,sample,slot_ns):
        if not self._arc:
            return super().next_command(w,goal,orientation,sample)
        if not self._current_grip() or self._glide is None:
            return None
        # Use FK consistently for both ends. A small measured TCP/FK
        # difference would otherwise send the yaw solver down the mixed IK path.
        actual=self.adapter.position_model.forward(sample.actual_q)[0]
        if math.dist(actual,sample.actual_tcp.p)>.0005:
            return None
        endpoint=self._glide.goal
        try:
            delta=w.heading(self._arc_goal)-w.heading(actual)
            self._glide.goal=w.advance(actual,(0.,0.,0.),(delta,0.,0.))
            proposal=self._glide.plan(self.clock()/1e9,sample.captured_ns/1e9,
                sample.actual_q,sample.target_q,sample.actual_qd,
                slot_time=None if slot_ns is None else slot_ns/1e9)
        finally:
            self._glide.goal=endpoint
        if proposal is None or not self._current_grip():
            return None
        p,q=self.adapter.position_model.forward(proposal.joints)
        if (math.dist(sample.actual_tcp.p,p)>min(.200,proposal.lead+.0005)
                or not self.adapter._joints_inside_limits(proposal.joints)
                or self.adapter._cartesian_singularity_guarded(proposal.joints)):
            return None
        return Pose(p=p,q=q),proposal.joints
