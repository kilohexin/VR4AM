"""Isolated V1.1 simulator session. Never used by the real adapter."""
import asyncio
import math
from collections import deque
from app.control.docker_grasp_session import DockerGraspSession, INPUT_NS
from app.schemas.messages import Pose
from candidates.tool import ToolGeometry
from candidates.chase200 import SpatialChase, SWEEP_INPUT_LIMITS
from candidates.v11_motion import still_current


class Confirmation:
    def __init__(self):
        self.pending=None

    def preview(self,pose,joints,now,withdrawal=0.):
        self.pending=(pose,tuple(joints),now,withdrawal)

    def accept(self,pose,joints,now,withdrawal=0.):
        saved,self.pending=self.pending,None
        return bool(saved and saved[0]==pose and 0<now-saved[2]<15_000_000_000
                    and abs(saved[3]-withdrawal)<.001
                    and len(joints)==len(saved[1])==6
                    and all(abs(x-y)<=.001 for x,y in zip(joints,saved[1])))


def transition(model,ik,source,destination,orientation,joints):
    geometry=ToolGeometry(model,ik,source,orientation)
    preview=geometry.downward(joints,search_inward=True)
    if not preview:
        return None
    if destination.clearance(model.forward(preview.turn[-1])[0])>=-1e-6:
        return preview
    # A feasible flip outside the destination sector is insufficient.
    # Continue the same local search from a stricter admissible radius.
    class Common(ToolGeometry):
        def _turn(self,q):
            if destination.clearance(model.forward(q)[0]) < -1e-6:
                raise ValueError('outside_destination')
            return super()._turn(q)
    return Common(model,ik,source,orientation).downward(joints,search_inward=True)


class Session(DockerGraspSession):
    feedback_lead_ns=0
    def __init__(self,adapter,binding,**kwargs):
        super().__init__(adapter,binding,**kwargs)
        if (not adapter._docker_test_container or adapter._docker_admission['port']!=13030
                or adapter._docker_admission['target']!='127.0.0.1'):
            raise ValueError('isolated_docker_required')
        self.confirm=Confirmation()
        self.frames=deque(maxlen=32)
        self.planner=None
        self.planned_from=None
        self.last_feedback=None
        self.spin_direction=0

    def offer(self,intent):
        was=self.gate.released
        super().offer(intent)
        if intent.kind=='release':
            self.frames.clear()
            return
        if intent.sweep is not None:
            self.confirm.pending=None
            if was:
                self.frames.clear()
            self.frames.append(intent)

    def scaled(self,item):
        return tuple(max(-limit,min(limit,x*self.sweep_scale))
                     for x,limit in zip(item.sweep,SWEEP_INPUT_LIMITS,strict=True))

    async def send(self,method,target,sample,live,**kwargs):
        result=await super().send(method,target,sample,live,**kwargs)
        if result is not None:
            a=self.adapter
            if method=='towardj':
                a.v11_writes=getattr(a,'v11_writes',0)+1
                a.v11_peak=max(getattr(a,'v11_peak',0.),1000*math.dist(sample.actual_tcp.p,target.p))
            elif method=='movel':
                a.v11_switches=getattr(a,'v11_switches',0)+1
        return result

    async def follow(self,initial,start):
        workspace=self.workspaces[self.grasp_pose]
        self.spin_direction=int(initial.spin)
        self.planner=SpatialChase(self.adapter.settings,self.adapter.position_model,workspace,
                                  self.orientation_at(self.grasp_pose,workspace.point(
                                      0.,math.hypot(*start.actual_tcp.p[:2]),start.actual_tcp.p[2])),profile='glide')
        self.planned_from=None
        self.last_feedback=start.actual_tcp.p
        try:
            await super().follow(initial,start)
        finally:
            self.frames.clear()
            self.planner.release()
            self.planner=None
            self.spin_direction=0

    def sweep_aim(self,workspace,sample,goal,previous):
        plan=self.planner
        self.planned_from=plan.endpoint.last
        while self.frames:
            item=self.frames.popleft()
            t=item.received_ns/1e9
            if (plan.latest is None and any(item.sweep) or
                    plan.latest is not None and not 0<t-plan.latest<INPUT_NS/1e9):
                self.reason="position_input_expired"
                self.tracking=False
                return previous
            plan.observe(t,sample.actual_tcp.p,self.scaled(item))
        self.last_feedback=sample.actual_tcp.p
        return plan.goal if plan.goal is not None else previous

    def tracking_lead(self,workspace,goal,actual):
        return .200

    def next_command(self,workspace,goal_position,orientation,sample):
        if not self.tracking:
            return None
        p=self.planner.plan(self.slot_ns/1e9,sample.captured_ns/1e9,sample.actual_q,
                            sample.target_q,sample.actual_qd)
        if p is None:
            return None
        pos,quat=self.adapter.position_model.forward(p.joints)
        return Pose(p=pos,q=quat),p.joints

    def _motion_intent_current(self,item):
        latest=self.gate.latest
        if latest is None or latest.spin!=item.spin or latest.sweep is None:
            return False
        return (item.spin!=0 or self.planned_from is None or
                still_current(self.scaled(item),self.scaled(latest),self.planned_from,
                              math.hypot(*self.last_feedback[:2])))

    def wrist_command(self,workspace,sample):
        tool=ToolGeometry(self.adapter.position_model,self.kinematics,workspace,self.orientations['top'])
        try:
            q=tool.roll(sample.actual_q,sample.target_q,sample.actual_tcp.p,self.spin_direction)
        except ValueError:
            return None
        p,rot=tool.model.forward(q)
        return Pose(p=p,q=rot),q

    async def change_pose(self,intent,start):
        desired=intent.grasp_pose
        if desired==self.grasp_pose:
            self.confirm.pending=None
            return
        a=self.adapter
        route=await asyncio.to_thread(transition,a.position_model,self.kinematics,
            self.workspaces[self.grasp_pose],self.workspaces[desired],
            self.orientations[desired],start.actual_q)
        self.check()
        if route is None:
            self.confirm.pending=None
            self.reason="grasp_switch_unreachable"
            return
        confirmed=self.confirm.accept(desired,start.actual_q,self.clock(),route.withdrawal_m)
        if route.approach and not confirmed:
            self.confirm.preview(desired,start.actual_q,self.clock(),route.withdrawal_m)
            self.reason="grasp_switch_confirm_"+str(round(1000*route.withdrawal_m))
            return
        prior=start.actual_q
        for withdrawal,q in ([(True,route.approach[-1])] if route.approach else [])+[(False,route.turn[-1])]:
            self.check()
            p,rot=a.position_model.forward(q)
            pose=Pose(p=p,q=rot)
            owner=a._hold_page_reads()
            try:
                sample=await self.snapshot()
                if (not self.quiet(sample) or max(abs(x-y) for x,y in zip(
                        sample.actual_q,prior,strict=True))>.002):
                    self.reason="grasp_switch_start_changed"
                    return
                if await self.send('movel',pose,sample,lambda:self.switch is intent) is None:
                    self.reason="grasp_switch_feedback_expired"
                    return
            finally:
                a._release_page_reads(owner)
            await self.settle(pose,timeout=20.,fixed_position=not withdrawal)
            prior=q
        self.grasp_pose=desired
        self.tool_roll=0.
