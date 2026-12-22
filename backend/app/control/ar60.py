"""AR60 field trial. No SDK imports or global runtime patches."""
from app.control.real_arm_sweep import RealTowardJSweepSession, SiteArmSweepWorkspace
from app.control.docker_grasp_session import ARRIVAL_RAD, nominal_forward_batch
from app.robots.finite_position_plan import angle
from app.commissioning.finite_position_site import MdhPositionModel
import math
from collections import deque

import numpy as np

FINE = .018
FAST = .060
JOINT_ONE_BOUND = .150
INPUT_NS = 100_000_000


def smoothstep(x):
    t = min(1., max(0., x))
    return t*t*(3.-2.*t)


class AdaptiveLead:
    """Estimate speed on accepted frames. Never predict beyond a received endpoint."""

    def __init__(self):
        self.samples = deque(maxlen=40)
        self.reset()

    def reset(self):
        self.samples.clear()
        self.direction = 0
        self.start_ns = None

    def observe(self, timestamp, yaw):
        if not math.isfinite(yaw):
            self.reset()
            return
        if self.samples:
            last_time, last_yaw = self.samples[-1]
            delta = yaw - last_yaw
            direction = (delta > 0.) - (delta < 0.)
            if not 0 < timestamp-last_time < INPUT_NS or abs(delta) < .00015:
                self.reset()
            elif self.direction and direction != self.direction:
                self.reset()
            else:
                self.direction = direction
        if not self.samples:
            self.start_ns = timestamp
        self.samples.append((timestamp, yaw))
        while len(self.samples) > 2 and timestamp-self.samples[1][0] >= 120_000_000:
            self.samples.popleft()

    def _rate(self, horizon_ns):
        # The longer window rejects packet jitter. The short one catches deceleration.
        now, yaw = self.samples[-1]
        for start, value in reversed(self.samples):
            if now-start >= horizon_ns:
                return abs(yaw-value)*1e9/(now-start)
        return 0.

    def lateral_limit(self, radius, turn, heading, now_ns):
        if not self.samples or self.direction*turn <= 0. or radius <= 0:
            return FINE
        now = self.samples[-1][0]
        if not 0 <= now_ns-now < INPUT_NS:
            return FINE
        run = now-self.start_ns
        if run < 80_000_000:
            return FINE
        # Averaging the long window avoids treating bunched arrivals as a fast hand.
        samples = self.samples
        t_origin, angle_origin = samples[0]
        times = [(t-t_origin)*1e-9 for t, _ in samples]
        angles = [a-angle_origin for _, a in samples]
        mean_t = sum(times)/len(times)
        slope = sum((t-mean_t)*a for t,a in zip(times,angles))/sum((t-mean_t)**2 for t in times)
        speed = radius * min(abs(slope), 1.25*self._rate(35_000_000))
        # Blend in over 160 ms. The target cannot outrun the observed hand.
        mix = smoothstep((speed-.120)/.080)*smoothstep((run-60e6)/160e6)
        remaining = radius*(math.pi/2-self.direction*heading)
        mix *= smoothstep((remaining-.040)/.085)
        limit = FINE + (FAST-FINE)*mix
        return max(FINE, min(limit, radius*JOINT_ONE_BOUND, abs(radius*turn)))


def joint_one_path(sample, joints):
    """Only admit pure analytic J1 rotation, with <=0.025 rad between path samples."""
    actual = np.asarray(sample.actual_q)
    target = np.asarray(sample.target_q)
    end = np.asarray(joints)
    if any(v.shape != (6,) or not np.isfinite(v).all() for v in (actual, target, end)):
        return None
    if np.max(np.abs(end[1:]-actual[1:])) > 1e-8:
        return None
    if np.max(np.abs(target[1:]-actual[1:])) > 1e-5:
        return None
    if abs(end[0]-actual[0]) > JOINT_ONE_BOUND+1e-10 or abs(end[0]-target[0]) > .20:
        return None
    return np.concatenate([np.linspace(start, end, 10) for start in (actual, target)])


FAST_MEMORY_NS = 400_000_000

class TaperLead(AdaptiveLead):
    def reset(self):
        super().reset()
        self.previous_heading = None
        self.desired_heading = None
        self.history = deque(maxlen=32)

    def observe(self, timestamp, yaw):
        super().observe(timestamp, yaw)
        if not self.direction:
            return
        while self.history and timestamp-self.history[0][0] >= FAST_MEMORY_NS:
            self.history.popleft()
        if timestamp-self.start_ns >= 220_000_000:
            self.history.append((timestamp, min(self._rate(100_000_000), 1.25*self._rate(35_000_000))))

    def lateral_limit(self, radius, turn, heading, now_ns):
        base=super().lateral_limit(radius,turn,heading,now_ns)
        if not self.history or self.direction*turn <= 0. or radius <= 0.:
            return base
        t,rate=self.history[-1]
        if not 0 <= now_ns-t < INPUT_NS or radius*rate >= .120:
            return base
        if self.previous_heading is None:
            return base
        desired=self.desired_heading if self.desired_heading is not None else heading+turn
        previous_fast=max(smoothstep((radius*v-.120)/.080) for at,v in self.history)
        edge=smoothstep((radius*(math.pi/2-self.direction*heading)-.040)/.085)
        # Midpoint of last acknowledged goal and latest input. Evaluate
        # the same midpoint during the path recheck (where turn is shorter).
        budget=FINE+(FAST-FINE)*previous_fast*edge
        middle=(desired+self.previous_heading)*.5
        distance=radius*self.direction*(middle-heading)
        return max(base,min(distance,budget,radius*JOINT_ONE_BOUND,abs(radius*turn)))


def braking_offset(qd, target_qd, radius, acceleration, retreat, ahead):
    if not all(math.isfinite(x) for x in (qd,target_qd,radius,acceleration,retreat,ahead)):
        return 0.
    if (acceleration<=0 or radius<=0 or abs(qd)*radius<.12 or qd*target_qd<=0
            or qd*retreat>=0 or abs(retreat)<.004 or qd*ahead<=0):
        return 0.
    # Kinematic length is a scale, not a bound on simulated stopping distance.
    return math.copysign(min(.018,radius*abs(retreat),radius*qd**2/(2*acceleration)),retreat)

def adjusted_goal(session, workspace, sample, goal, previous):
    if not getattr(session,'speed_brake',False) or session.gate.released:
        return goal
    f=session.gate.latest
    lead=getattr(session,'_adaptive',None)
    if (not f or f.kind!='held' or f.spin or not f.sweep
            or not lead or not lead.direction or lead.direction!=session._hand_direction
            or len(lead.samples)<2 or lead.samples[-1][0]!=f.received_ns):
        return goal
    actual=sample.actual_tcp.p
    radius=math.hypot(*actual[:2])
    if any(abs(math.hypot(*p[:2])-radius)>1e-5 or abs(p[2]-actual[2])>1e-5 for p in (goal,previous)):
        return goal
    here=workspace.heading(actual)
    qd=sample.actual_qd[0]
    retreat=lead.samples[-1][1]-lead.samples[0][1]
    if (retreat*lead.direction<=0 or (workspace.heading(previous)-here)*qd<=0
            or not all(abs(v)<.002 for v in sample.actual_qd[1:])):
        return goal
    offset=braking_offset(qd,sample.target_qd[0],radius,session.sweep_acceleration,
                          retreat,workspace.heading(goal)-here)
    if not offset:
        return goal
    # In the real workspace heading is local to the saved ready frame.
    local=workspace.sector.point(here+offset/radius,radius,actual[2])
    candidate=tuple(map(float,workspace.frame.apply(local)))
    if workspace.clearance(candidate)<0 or abs(here+offset/radius)>math.pi/2:
        return goal
    return candidate
def braking_lead(lead, direction, remaining_turn):
    # Reduce pursuit only when a reversing hand is still ahead of the arm.
    # Never put the goal beyond the hand or on the other side of the TCP.
    return min(.001, lead) if direction * remaining_turn < 0 else lead



class RealSweep60Session(RealTowardJSweepSession):
    speed_brake=True
    aim_kind="normal"
    def __init__(self, adapter, *args, **kwargs):
        if getattr(adapter,'ar60_enabled',False) is not True or not adapter.position_real_grasp_controls:
            raise ValueError('ar60_profile_required')
        self._adaptive=TaperLead()
        self._hand_direction=0
        super().__init__(adapter,*args,**kwargs)

    def offer(self,intent):
        latest=self.gate.latest
        super().offer(intent)
        self._hand_direction=0
        if self.gate.released or intent.spin or intent.sweep is None:
            self._adaptive.reset()
            return
        if (latest is None or latest.kind!='held' or latest.sweep is None
                or latest.generation!=intent.generation):
            self._adaptive.reset()
        else:
            delta=intent.sweep[0]-latest.sweep[0]
            self._hand_direction=(delta>0.)-(delta<0.)
        self._adaptive.observe(intent.received_ns,intent.sweep[0]*self.sweep_scale)

    def sweep_aim(self,workspace,sample,goal,previous):
        self.aim_kind="normal"
        f=self.gate.latest
        if (not f or self.gate.released or f.kind!='held' or not f.sweep or f.spin
                or not 0<=self.clock()-f.received_ns<INPUT_NS):
            return goal
        # Project only this fast lateral step onto the J1 arc. Never mutate the
        # mapped goal, so radial and Z offsets remain pending for the next plan.
        actual=sample.actual_tcp.p
        r=math.hypot(*actual[:2])
        here=workspace.heading(actual)
        turn=workspace.heading(goal)-here
        def residual(p):
            return math.hypot(math.hypot(*p[:2])-r,p[2]-actual[2])
        def arc(p):
            return tuple(map(float,workspace.frame.apply(
                workspace.sector.point(workspace.heading(p),r,actual[2]))))
        aligned=(residual(goal)<=min(.004,abs(turn)*r*.10)
                 and residual(previous)<=.004)
        # During reversal the old target can still lie ahead of the TCP.
        # Use actual & target velocity only when the confirmed retreat is lateral.
        if aligned:
            brake=adjusted_goal(self,workspace,sample,arc(goal),arc(previous))
            if (workspace.heading(brake)-here)*turn<0:
                self.aim_kind='brake'
                return brake
        if (residual(goal)<=.00001 or not aligned or self._adaptive.direction*turn<=0
                or self._adaptive.direction!=self._hand_direction):
            return goal
        proposed=arc(goal)
        if workspace.clearance(proposed)<0:
            return goal
        cap=self.tracking_lead(workspace,proposed,actual)
        if cap<=.040:
            return goal
        self.aim_kind='lateral_arc'
        return proposed

    def tracking_lead(self,workspace,goal,actual):
        normal=super().tracking_lead(workspace,goal,actual)
        f=self.gate.latest
        if (self.gate.released or not f or f.kind!='held' or f.spin or f.sweep is None
                or not isinstance(workspace,SiteArmSweepWorkspace)
                or not 0<=self.clock()-f.received_ns<INPUT_NS):
            return normal
        r=math.hypot(*actual[:2])
        heading=workspace.heading(actual)
        turn=workspace.heading(goal)-heading
        lateral=r*turn
        off_axis=math.hypot(math.hypot(*goal[:2])-r,goal[2]-actual[2])
        a=self._adaptive
        a.previous_heading=a.desired_heading=None
        prior=getattr(self.mailbox,'final_pose',None)
        if prior and all(abs(p[2]-actual[2])<=.00001 and abs(math.hypot(*p[:2])-r)<=.00001
                         for p in (goal,prior.p)):
            a.previous_heading=workspace.heading(prior.p)
            a.desired_heading=workspace.heading(goal)
        cap=a.lateral_limit(r,turn,heading,self.clock())
        if off_axis>.00001:
            cap=min(cap,.040,.099*r)
        if cap>FINE:
            normal=math.hypot(lateral,off_axis)/math.hypot(lateral/cap,off_axis/.014)
        if (abs(math.hypot(*goal[:2])-r)<=.00001 and abs(goal[2]-actual[2])<=.00001
                and a.direction==self._hand_direction):
            return braking_lead(normal,a.direction,turn)
        return normal

    def goal_joints(self,workspace,goal,sample):
        actual=sample.actual_tcp.p
        turn=workspace.heading(goal.p)-workspace.heading(actual)
        if abs(turn)<=.10:
            return super().goal_joints(workspace,goal,sample)
        # Only a verified J1-only sweep can use the extended joint displacement.
        f=self.gate.latest
        model=self.adapter.position_model
        if (self.gate.released or not f or f.kind!='held' or f.spin or f.sweep is None
                or type(model) is not MdhPositionModel or not isinstance(workspace,SiteArmSweepWorkspace)
                or not 0<=self.clock()-f.received_ns<INPUT_NS):
            return None
        radius=math.hypot(*actual[:2])
        cap=self._adaptive.lateral_limit(radius,turn,workspace.heading(actual),self.clock())
        if (radius*abs(turn)>cap+1e-9 or cap<=FINE
                or abs(math.hypot(*goal.p[:2])-radius)>.00001 or abs(goal.p[2]-actual[2])>.00001
                or workspace.clearance(goal.p)<-1e-10):
            return None
        joints=(sample.actual_q[0]+turn,*sample.actual_q[1:])
        path=joint_one_path(sample,joints)
        if path is None or not (np.all(path>=self.kinematics.lower) and np.all(path<=self.kinematics.upper)):
            return None
        p,q=model.forward(joints)
        if math.dist(p,goal.p)>.00005 or angle(q,goal.q)>math.radians(.25):
            return None
        for point,orientation in nominal_forward_batch(path,model.tool):
            if (not workspace.contains_feedback(point)
                    or angle(orientation,self.orientation_at(self.grasp_pose,point))>ARRIVAL_RAD):
                return None
        return tuple(map(float,joints))

    def _sweep_target_changed(self, proposed, previous, intent, previous_intent, *, allow_fine):
        if not super()._sweep_target_changed(proposed, previous, intent, previous_intent, allow_fine=allow_fine):
            return False
        workspace = self.workspaces[self.grasp_pose]
        if not isinstance(workspace, SiteArmSweepWorkspace):
            return True
        radius = math.hypot(*previous[:2])
        for point in (proposed, intent, previous_intent):
            if abs(math.hypot(*point[:2])-radius) > .00001 or abs(point[2]-previous[2]) > .00001:
                return True

        prior = workspace.heading(previous)
        request = workspace.heading(intent)
        last_request = workspace.heading(previous_intent)
        delta = workspace.heading(proposed) - prior
        # Reversal can arrive between dispatches, before the new hand position
        # crosses the last sampled request. Let the normal planner handle it.
        direction = getattr(self, "_hand_direction", 0)
        if direction:
            # While the hand retreats the robot can still be lagging behind
            # it. Do not chase that gap by issuing a new opposite target.
            return direction * delta > 0.
        if delta * (request - last_request) > 1e-12:
            return True
        # Reuse the existing no-change path. Nothing is enqueued and no
        # extra goal is emitted when the hand releases or feedback goes stale.
        return delta * (request - prior) >= -1e-12
