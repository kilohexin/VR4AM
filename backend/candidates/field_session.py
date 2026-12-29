"""Independent AR200 sweep transport adapter, previewed only, never auto-selected."""
import asyncio
from collections import deque
import math

from app.control.ar60_smooth import SmoothSweepSession
from app.control.docker_grasp_session import ARRIVAL_RAD, SWEEP_TARGET_DELTA_M, GraspTrackingSession
from candidates.field_input import GripSync
from candidates.direct_follow import FixedPlanner
from app.control.finite_position_types import INPUT_NS, SWEEP_INPUT_LIMITS
from app.schemas.messages import Pose
from candidates.field_glide import ReleasePlanner, sweep_only
from candidates.field_recovery import RECOVERY_RAD, recovery_error


class _WaitForGrip(Exception):
    """Only consumed by the synchronous offer currently being checked."""


class FieldTracking:
    fixed_origin=False
    release_pending=False
    lead_profile='v11-glide-j1-sprint-050'
    planner_class=ReleasePlanner

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self._grip_up=False
        self._frames=deque(maxlen=32)
        self._zero=None
        self._cross=deque(maxlen=32)
        self._glide=None
        self._arc=False
        self._arc_goal=None
        self._correcting_gap=False
        self._sweep_origin=None
        self._slow_turn=None
        self._mixed=False
        self._sync=GripSync(allow_drain=self.fixed_origin)
        self._align=None
        self._incoming=None
        self._still_hand=None

    def check(self):
        # A neutral hand is not an active motion lease. Verification still
        # requires robot feedback and all connection/authority checks.
        if (self.fixed_origin and self.gate.released and not self.switch
                and not self.short_input_gap and self.phase != 'fault'
                and (self.phase in ('ready','hold') or self._grip_up)):
            return GraspTrackingSession.check(self)
        active=self.gate.latest
        sync=self._sync
        if (self.tracking and self.phase=='executing' and not self.short_input_gap
                and not self.boundary_pause and not self.gate.released
                and active is not None and active.sweep is not None and not active.spin
                and sync.last is not None):
            # Same health and authority checks as RealTowardJSweepSession.
            # Measure ages AFTER the synchronous checks, including when
            # offer() crosses the freshness boundary during validation.
            GraspTrackingSession.check(self)
            _,head_age=self._headset_age()
            beat=self.heartbeat()
            now=self.clock()
            if sync.deadline is None and 0<=now-active.received_ns<INPUT_NS and 0<=head_age<INPUT_NS:
                return
            starting=sync.deadline is None
            if sync.eligible(active,beat,now):
                if starting:
                    self._sync_event('waiting',active)
                incoming=self._incoming
                if incoming is None or incoming.kind=='release':
                    return
                try:
                    if sync.confirm(active,incoming,beat,now):
                        return
                    raise _WaitForGrip
                except ValueError:
                    # Invalid continuity cannot be repaired by a later frame.
                    sync.reset()
            if now-active.received_ns<INPUT_NS and 0<=head_age<INPUT_NS:
                self.tracking=False
                self.short_input_gap=True
                raise ValueError('position_input_expired')
        super().check()

    def _sync_event(self,outcome,item):
        self.adapter._schedule_sdk_diagnostic(dict(kind='field_grip_sync',
            outcome=outcome,generation=item.generation,input_seq=item.seq,
            headset_seq=self.heartbeat().frame.seq,entered_steps=self.steps))

    def _motion_intent_current(self,planned_intent):
        sync=self._sync
        if planned_intent.sweep is not None and not planned_intent.spin:
            if (sync.deadline is not None or planned_intent.seq<sync.confirmed_seq
                    or not sync.paired(self.heartbeat()) or not self._current_grip()):
                return False
        return super()._motion_intent_current(planned_intent)

    async def synchronize_grip(self):
        # Wake directly on input, without polling the SDK. The next iteration
        # must discard feedback that aged out while the pair was in transit.
        sync=self._sync
        if not self.tracking or sync.last is None:
            return
        if (sync.deadline is None and sync.paired(self.heartbeat())
                and self._current_grip() and self.clock()-sync.last.received<INPUT_NS):
            return
        self.check()
        sync.changed.clear()
        timeout=.006 if sync.deadline is None else max(0,(sync.deadline-self.clock())/1e9)
        try:
            await asyncio.wait_for(sync.changed.wait(),timeout)
        except asyncio.TimeoutError:
            pass
        if self.tracking:
            self.check()

    def grip_slot_ready(self,sample):
        # A delayed frame cannot borrow pre-gap feedback. The follow loop
        # releases the page-read guard and samples again before planning.
        return (self._sync.deadline is None and self._sync.paired(self.heartbeat())
                and (self._align is None or sample.captured_ns>=self._align.received_ns))

    def inherit_grasp_after_verified_stop(self,previous,*,boundary=False):
        super().inherit_grasp_after_verified_stop(previous,boundary=boundary)
        if not boundary and (previous.short_input_gap or getattr(previous,'release_pending',False)):
            error=recovery_error(self,self.adapter._snapshot)
            if not error<=RECOVERY_RAD:
                raise ValueError('grasp_recovery_pose_unverified')
            self._correcting_gap=error>ARRIVAL_RAD

    def _start_limit(self,intent):
        if self._correcting_gap and intent.sweep is not None and not intent.spin and intent.grasp_pose is None:
            return RECOVERY_RAD
        return ARRIVAL_RAD

    async def snapshot(self,*,following=False):
        sample=await super().snapshot(following=following)
        if following and self.tracking:
            # Give already-ready input (including release) a turn before
            # planning. Never advance either the input or feedback timestamp.
            await asyncio.sleep(0)
            self.check()
        return sample

    def offer(self,item):
        new=self.gate.released
        current=self.gate.latest
        sync_before=current and current.sweep is not None and not current.spin
        if new or item.kind=='release':
            self._geometry_cache=None
        sync=self._sync
        self._incoming=item
        try:
            super().offer(item)
        except _WaitForGrip:
            self._sync_event('confirming',item)
            return
        finally:
            self._incoming=None
        bridging=sync.deadline is not None and item.kind=='held'
        sync.accepted(item,self.heartbeat())
        if item.kind=='release':
            self._grip_up=self._grip_up or bool(sync_before and not self.switch)
        elif item.kind=='held':
            self._grip_up=False
        if bridging:
            self._sync_event('paired',item)
            self._clear_turn()
            self._adaptive.reset()
            self._hand_direction=0
            self._align=item
            if self.fixed_origin:
                self._cross.clear()
                # Preserve a not-yet-consumed zero until we acquire feedback.
                self._frames.clear()
            else:
                self._still_hand=item.sweep
        if new or self.gate.released or item.sweep is None or item.spin:
            self._align=None
            self._still_hand=None
        if new or self.gate.released or item.sweep is None or item.spin or (bridging and not self.fixed_origin):
            self._frames.clear()
            self._cross.clear()
            self._glide=None
            self._arc=False
            self._arc_goal=None
            self._sweep_origin=None
            self._slow_turn=None
            self._mixed=False
        if item.sweep is not None and not item.spin and not self.gate.released:
            if self.fixed_origin:
                if new:
                    # The gate validates the zero on every new grip.
                    self._zero=item
                elif len(self._frames)==self._frames.maxlen:
                    # No planning opportunity for an entire history. Drop old
                    # trend, keep the reference and the latest accepted pair.
                    self._frames.clear()
                    self._cross.clear()
                    self._align=item
            self._frames.append(item)
        elif self.fixed_origin:
            self._zero=None

    def sweep_aim(self,w,sample,goal,previous):
        # Keep the field controller, the calibrated tool and absolute site box.
        p=sample.actual_tcp.p
        if self._sync.deadline is not None:
            return previous
        self._sweep_origin=None
        if self._glide is None:
            center=w.frame.apply(w.sector.point(0.,math.hypot(*p[:2]),p[2]))
            self._glide=self.planner_class(self.adapter.settings,self.adapter.position_model,
                w,self.orientation_at(self.grasp_pose,center),acceleration=self.sweep_acceleration)
        plan=self._glide
        while self._frames:
            frame=self._frames.popleft()
            t=frame.received_ns/1e9
            if frame is self._align:
                # Consume the missing hand travel. Do not catch up to an old
                # endpoint or retract through a still-running accepted target.
                self._align=None
                if self.fixed_origin:
                    hand=tuple(max(-limit,min(limit,x*self.sweep_scale))
                               for x,limit in zip(frame.sweep,SWEEP_INPUT_LIMITS,strict=True))
                    if plan.endpoint.origin is None:
                        if self._zero is None or any(self._zero.sweep):
                            raise ValueError('grip_zero_required')
                        plan.observe(self._zero.received_ns/1e9,p,(0.,)*3)
                    plan.resume(t,p,hand)
                    self._cross.append((t,*hand[1:]))
                    continue
                plan.observe(t,p,(0.,0.,0.))
                plan.endpoint.last=tuple(max(-limit,min(limit,x*self.sweep_scale))
                    for x,limit in zip(frame.sweep,SWEEP_INPUT_LIMITS,strict=True))
                for axis,value in zip(plan.endpoint.axes,plan.endpoint.last,strict=True):
                    axis.extreme=value
                if self.motion_id is not None and sample.running_motion==self.motion_id:
                    plan.goal=tuple(previous)
                continue
            if ((plan.latest is None and any(frame.sweep)) or
                    (plan.latest is not None and not 0<t-plan.latest<INPUT_NS/1e9)):
                self._arc=False
                self.tracking=False
                self.reason='position_input_expired'
                if self.fixed_origin:
                    self.short_input_gap=True
                    raise ValueError(self.reason)
                return previous
            hand=tuple(max(-limit,min(limit,x*self.sweep_scale))
                       for x,limit in zip(frame.sweep,SWEEP_INPUT_LIMITS,strict=True))
            old_goal=plan.goal
            plan.observe(t,p,hand)
            if not self.fixed_origin and 0 in plan.endpoint.rebased:
                self._slow_turn=None
                # Only soften a low-speed correction while still chasing a
                # distant endpoint. The 10 mm reversal detector itself stays
                # active. Never project a new waypoint past measured yaw.
                if (old_goal is not None and self._gentle_yaw(p)
                        and abs(w.heading(old_goal)-w.heading(p))*math.hypot(*p[:2])>.060):
                    self._slow_turn=hand[0]
            if self._slow_turn is not None:
                if abs(hand[0]-self._slow_turn)*math.hypot(*p[:2])>=.010 or not self._gentle_yaw(p):
                    self._slow_turn=None
                else:
                    # Request no additional yaw, including no return to an
                    # earlier brake point if the arm coasted past it.
                    dr=math.hypot(*plan.goal[:2])-math.hypot(*p[:2])
                    plan.goal=w.advance(p,(0.,)*3,(0.,dr,plan.goal[2]-p[2]))
            self._cross.append((t,*hand[1:]))
            while len(self._cross)>1 and self._cross[1][0]<=t-.12:
                self._cross.popleft()
        if plan.goal is None or not self._current_grip():
            self._arc=False
            return previous
        if self._still_hand is not None:
            delta=[(b-a)*self.sweep_scale for a,b in zip(self._still_hand,self.gate.latest.sweep,strict=True)]
            delta[0]*=math.hypot(*p[:2])
            if math.hypot(*delta)<SWEEP_TARGET_DELTA_M:
                return previous
            self._still_hand=None
        if getattr(sample,'motion_state',None)!='FINISHED' or getattr(sample,'running_motion',None) is not None:
            self._sweep_origin=p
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
        # Exit at the original 4 mm threshold. After a mixed-axis excursion
        # require a quieter hand before re-arming fast yaw.
        if recent is not None:
            if self._arc and recent>.004:
                self._mixed=True
            elif recent<=.003:
                self._mixed=False
        self._arc=(not self._correcting_gap and not self._mixed and self._slow_turn is None
                   and w.clearance(p)>=0 and sweep_only(arc,transverse,recent))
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

    def _gentle_yaw(self,p):
        if len(self.history)<2:
            return False
        first,last=self.history[0],self.history[-1]
        elapsed=(last[0]-first[0])*1e-9
        if elapsed<.035:
            return False
        travel=abs(last[1][0]-first[1][0])*math.hypot(*p[:2])
        return travel<min(.008,.12*elapsed)

    def _sweep_target_changed(self,proposed,previous,intent,previous_intent,*,allow_fine):
        if self._still_hand is not None or self._sync.deadline is not None:
            return False
        if not super()._sweep_target_changed(proposed,previous,intent,previous_intent,
                                              allow_fine=allow_fine):
            return False
        # Both the pre-IK point and the final validated command pass here.
        # A shorter or IK-limited horizon must not pull an unfinished sweep
        # back while the operator is still asking for forward progress.
        p=self._sweep_origin
        if (p is None or self._glide is None or self._slow_turn is not None
                or self.aim_kind not in ('glide','slide','spatial')):
            return True
        w=self.workspaces[self.grasp_pose]
        r=math.hypot(*p[:2])
        here=w.heading(p)
        prior=(w.heading(previous)-here)*r
        gap=(w.heading(self._glide.goal)-here)*r
        advance=(w.heading(proposed)-w.heading(previous))*r
        if (abs(prior)>.010 and prior*gap>0 and abs(gap)>=abs(prior)
                and prior*advance<0 and abs(advance)>.010
                and not self._reverse(w,p,self._glide.goal)):
            return False
        return True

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
        with self._glide.slot_poses() as forward:
            return self._arc_command(w,sample,slot_ns,forward)

    def _arc_command(self,w,sample,slot_ns,forward):
        actual=forward(sample.actual_q)[0]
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
        p,q=forward(proposal.joints)
        if (math.dist(sample.actual_tcp.p,p)>min(.200,proposal.lead+.0005)
                or not self.adapter._joints_inside_limits(proposal.joints)
                or self.adapter._cartesian_singularity_guarded(proposal.joints)):
            return None
        return Pose(p=p,q=q),proposal.joints


class FieldGlideSession(FieldTracking, SmoothSweepSession):
    """Original benchmark and rollback policy."""


class DirectTracking(FieldTracking):
    lead_profile='v11-step-fixed-200-050'
    planner_class=FixedPlanner
    fixed_origin=True

    def _sweep_target_changed(self,*args,**kwargs):
        # Allow the shorter brake waypoint only on a confirmed return stroke.
        if (self._arc and self._sync.deadline is None and self._glide is not None
                and self._glide.endpoint.retreating):
            return GraspTrackingSession._sweep_target_changed(*args,**kwargs)
        return super()._sweep_target_changed(*args,**kwargs)

    def step_current(self,planned,sample,point,timing):
        """Recheck an already path-validated step, never replace its geometry."""
        latest=self.gate.latest
        now=self.clock()
        reason=None
        if self.closed or not self.tracking or self.gate.released or latest is None:
            reason='released'
        elif (planned.session_id!=latest.session_id or planned.generation!=latest.generation
              or planned.seq>latest.seq or planned.seq<self._sync.confirmed_seq
              or self._align is not None):
            reason='rebound'
        elif (not 0<=now-planned.received_ns<INPUT_NS
              or not 0<=now-sample.captured_ns<INPUT_NS):
            reason='expired'
        elif (not self.grip_slot_ready(sample) or latest.spin or latest.sweep is None
              or not self._motion_intent_current(latest)):
            reason='unpaired'
        elif latest is not planned:
            reason=self._step_conflict(planned,latest,sample.actual_tcp.p,point)
            # Projecting a batch may consume the remainder of either lease.
            end=self.clock()
            if not (0<=end-planned.received_ns<INPUT_NS and 0<=end-sample.captured_ns<INPUT_NS):
                reason='expired'
        if reason is not None:
            self.adapter._schedule_sdk_diagnostic(dict(kind='field_step_skip',reason=reason,
                generation=planned.generation,input_seq=planned.seq,
                latest_seq=latest.seq if latest else None))
            return False
        timing['entry_input_seq']=latest.seq
        return True

    def _step_conflict(self,planned,latest,p,point):
        # Only consider frames received during this solve. Keep the original
        # sample, slot, path, sequence and authority deadline. Never bridge
        # a release or a missing intermediate frame.
        plan=self._glide
        if (not self._frames or self._frames[-1] is not latest or plan is None
                or plan.endpoint.origin is None or planned.sweep is None):
            return 'history'
        w=self.workspaces[self.grasp_pose]
        radius=math.hypot(*p[:2])
        yaw=w.heading(p)
        def displacement(q):
            return ((w.heading(q)-yaw)*radius,math.hypot(*q[:2])-radius,q[2]-p[2])
        step=displacement(point)
        length=math.hypot(*step)
        if not math.isfinite(length) or length<1e-8:
            return 'empty'
        unit=tuple(v/length for v in step)
        def projection(vec):
            return sum(u*v for u,v in zip(unit,vec,strict=True))
        anchor,zero=plan.endpoint.edge or (plan.endpoint.origin,(0.,)*3)
        last=planned
        for item in self._frames:
            if (item.seq!=last.seq+1 or item.session_id!=planned.session_id
                    or item.generation!=planned.generation or item.sweep is None or item.spin
                    or not all(map(math.isfinite,item.sweep))):
                return 'history'
            if item.sweep==last.sweep:
                last=item
                continue
            delta=tuple((x-y)*scale*self.sweep_scale for x,y,scale in
                        zip(item.sweep,last.sweep,(radius,1.,1.),strict=True))
            if projection(delta)<-1e-9:
                return 'reverse'
            hand=tuple(max(-limit,min(limit,x*self.sweep_scale)) for x,limit in
                       zip(item.sweep,SWEEP_INPUT_LIMITS,strict=True))
            aim=w.advance(anchor,zero,hand)
            remaining=displacement(aim)
            along=projection(remaining)
            if not along>=length-1e-9:
                return 'past_target'
            # A small direction change cannot justify a large cross-track
            # displacement, even when there is substantial outstanding travel.
            if not along>=math.cos(math.radians(15))*math.hypot(*remaining):
                return 'direction'
            if w.clearance(aim)<=1e-9:
                anchor,zero=aim,hand
            last=item
        return None

    _geometry_cache=None

    def _lead_lengths(self,cap,p,goal):
        # Use the first Newton update only to estimate an initial length
        # within the existing 0.10 rad local IK test. Every
        # candidate still goes through the original full path checks.
        seed=getattr(self,'_slot_seed',None)
        if seed is not None and self.aim_kind=='spatial' and cap>.02:
            import numpy as np
            w=self.workspaces[self.grasp_pose]
            pt=w.next_target(goal,p,cap)
            pose=Pose(p=pt,q=self.orientation_at(self.grasp_pose,pt))
            try:
                error,j=self.kinematics.inverse_linearization(pose,seed)
                peak=float(np.max(np.abs(np.linalg.solve(j,-error))))
                if math.isfinite(peak) and peak>.10:
                    cap=max(.014,min(cap,.093*math.dist(pt,p)/peak))
            except (ValueError,np.linalg.LinAlgError):
                pass
        yield from super()._lead_lengths(cap,p,goal)

    def _geometry_key(self,w,aim,sample):
        # Never reuse moving feedback, turn decisions or trajectory authority.
        # For a held, stationary mixed-axis aim the IK problem at identical
        # input coordinates can outlive one feedback lease. Only cache its
        # exact mathematical solution, not an RPC, timestamp or motion ID.
        p=sample.actual_tcp.p
        if (self.aim_kind!='spatial' or self._correcting_gap or self._reverse(w,p,aim)
                or any(sample.actual_qd) or any(sample.target_qd)
                or tuple(sample.actual_q)!=tuple(sample.target_q)):
            return None
        return (w,self.grasp_pose,self.tool_roll,tuple(aim),tuple(p),tuple(sample.actual_q),
                self.tracking_lead(w,aim,p),self.sweep_scale,self.sweep_acceleration)

    async def plan_at_slot(self,w,aim,orientation,sample,slot_ns):
        # The bounded mixed-axis IK ladder may run longer than an XR frame.
        # Keep SDK access, admission and stop ownership on the control loop.
        # The worker only reads a copy of the gesture and immutable geometry.
        if self._arc:
            return self.next_command_at_slot(w,aim,orientation,sample,slot_ns)
        if self.closed or not self.tracking or not self._current_grip():
            return None
        key=self._geometry_key(w,aim,sample)
        if (key is not None and self._geometry_cache is not None and self._geometry_cache[0]==key
                and self.grip_slot_ready(sample) and 0<=self.clock()-sample.captured_ns<INPUT_NS):
            return self._geometry_cache[1]
        from copy import copy
        shadow=copy(self)
        shadow.gate=copy(self.gate)
        shadow._slot_seed=tuple(sample.actual_q)
        # Solve pure geometry using the captured frame only. This copy never
        # writes or grants freshness. Real time is rechecked below and at SDK entry.
        shadow.clock=lambda: started
        shadow.history=self.history.copy()
        shadow._adaptive=copy(self._adaptive)
        shadow._adaptive.samples=self._adaptive.samples.copy()
        shadow.mailbox=copy(self.mailbox)
        started=self.clock()
        worker=[]
        def solve():
            import time
            start=time.perf_counter_ns()
            result=shadow.next_command_at_slot(w,aim,orientation,sample,slot_ns)
            worker.append((time.perf_counter_ns()-start)/1e6)
            return result
        result=await asyncio.to_thread(solve)
        if (result is not None and key is not None and self.tracking and not self.closed
                and all(abs(a-b)<=.10 for a,b in zip(result[1],sample.actual_q,strict=True))):
            self._geometry_cache=(key,result)
        if self.tracking and not self._sync.paired(self.heartbeat()):
            await self.synchronize_grip()
        now=self.clock()
        cause=('released' if self.closed or not self.tracking or not self._current_grip()
               else 'pair' if not self.grip_slot_ready(sample)
               else 'feedback' if not 0<=now-sample.captured_ns<INPUT_NS
               else 'ik' if result is None else None)
        if cause:
            self.adapter._schedule_sdk_diagnostic(dict(kind='direct_mixed_skip',reason=cause,
                generation=self.binding.generation,elapsed_ms=(now-started)/1e6,
                solver_ms=worker[0],cacheable=key is not None,
                age_ms=(now-sample.captured_ns)/1e6,goal_distance=math.dist(aim,sample.actual_tcp.p)))
            return None
        return result

    def handoff_release(self,initial):
        # Called after the last owned write returned and the page lock was
        # released. Keep motion flags until RobotControl verifies the stop.
        if (not self._grip_up or not self.gate.released or self.closed
                or self.motion_id is None or initial.sweep is None or initial.spin):
            return False
        self.release_pending=True
        self.phase='draining'
        self.reason=None
        return True


class DirectFieldSession(DirectTracking, SmoothSweepSession):
    """The packaged on-site profile. Native ownership remains in the adapter."""
