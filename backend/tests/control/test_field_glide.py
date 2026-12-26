"""Site-frame planner checks. No client, hardware or SDK imports."""
import math
import pytest
from tests.control.test_ar60 import rig
from candidates.field_glide import FieldPlanner


def setup():
    s,_,w,sample,_=rig()
    a=s.adapter
    xyz=sample.actual_tcp.p
    center=w.frame.apply(w.sector.point(0,math.hypot(*xyz[:2]),xyz[2]))
    p=FieldPlanner(a.settings,a.position_model,w,s.orientation_at('side',center),acceleration=9.)
    return p,w,sample


def test_batched_extrema_keep_site_reserve_and_sector_limits():
    import numpy as np
    plan,w,s=setup()
    p=s.actual_tcp.p
    points=[p]
    for i in range(3):
        for bound in (w._command_lower,w._command_upper):
            for offset in (-.001001,-.001,0,.001,.001001):
                points.append((*p[:i],bound[i]+offset,*p[i+1:]))
    points.extend(plan.w.point(a,math.hypot(*p[:2]),p[2]) for a in np.linspace(-2,2,101))
    for threshold in (.001,-1e-9):
        for group in ([p],points,*([p,x] for x in points)):
            assert plan.w.clear_at_least(group,threshold)==all(w.clearance(x)>=threshold for x in group)


def test_batch_path_keeps_scalar_acceptance_and_first_failure():
    import numpy as np
    from scipy.spatial.transform import Rotation
    from app.control.docker_grasp_session import ARRIVAL_RAD
    plan,w,s=setup()
    p=s.actual_tcp.p
    positions=[plan.w.point(a,math.hypot(*p[:2]),p[2]) for a in np.linspace(-.35,.35,15)]
    good=[(x,plan._orientation(x).as_quat()) for x in positions]
    for err in (0.,.999999,1.,1.000001,2.):
        for i in (0,6,14):
            poses=list(good)
            x=poses[i][0]
            poses[i]=(x,-(plan._orientation(x)*Rotation.from_euler('x',err,degrees=True)).as_quat())
            for invalid in (None,3,13):
                trial=poses.copy()
                if invalid is not None:
                    trial[invalid]=((p[0],p[1],w.upper[2]+.1),poses[invalid][1])
                plan.reason='test'
                ref=super(FieldPlanner,plan)._poses_ok(iter(trial))
                reason=plan.reason
                plan.reason='test'
                assert plan._poses_ok(iter(trial))==ref
                assert plan.reason==reason
                if err>math.degrees(ARRIVAL_RAD) or invalid is not None:
                    assert not ref


def test_site_planner_does_not_use_docker_coordinates():
    planner,w,s=setup()
    xyz=s.actual_tcp.p
    reconstructed=planner.w.point(w.heading(xyz),math.hypot(*xyz[:2]),xyz[2])
    assert math.dist(xyz,reconstructed)<1e-8


def test_elapsed_planning_overhead_does_not_move_the_next_slot():
    plan,w,s=setup()
    rate=(1.1,0,0,0,0,0)
    for i in range(32):
        plan.observe(i*.02,s.actual_tcp.p,(.04*i,0.,0.))
    def at(now,slot,stamp):
        return plan.plan(now,stamp,s.actual_q,s.target_q,rate,slot_time=slot)
    assert at(.622,.620,.60)
    plan.observe(.69,s.actual_tcp.p,(1.32,0.,0.))
    assert not at(.720,.719,.70)  # Outer slot still too early.
    assert not at(.720,.721,.70)  # Future slot.
    assert at(.7205,.7205,.70)  # 98.5 ms between computations, 100.5 between slots.
    plan.observe(.76,s.actual_tcp.p,(1.40,0.,0.))
    assert not at(.835,.821,.73)  # Old feedback, even if current at slot start.
    assert not at(.862,.821,.81)  # Expired Grip, even if current at slot start.
    assert plan.last_slot==.7205


def test_same_pose_fk_is_reused_only_inside_one_plan(monkeypatch):
    plan,w,s=setup()
    for i in range(32):
        plan.observe(i*.02,s.actual_tcp.p,(.04*i,0.,0.))
    calls=[]
    forward=plan.model.forward
    def counted(q):
        calls.append(tuple(q))
        return forward(q)
    monkeypatch.setattr(plan.model,'forward',counted)
    for now in (.62,.74):
        if now>.62:
            plan.observe(.68,s.actual_tcp.p,(1.31,0.,0.))
            plan.observe(now,s.actual_tcp.p,(1.41,0.,0.))
        calls.clear()
        cmd=plan.plan(now,now-.01,s.actual_q,s.target_q,(1.1,0,0,0,0,0))
        assert cmd and tuple(s.actual_q) in calls and tuple(cmd.joints) in calls
        assert len(calls)==len(set(calls))


@pytest.mark.parametrize('direction',[-1,1])
def test_field_uses_validated_arc_and_discards_stale_input(direction):
    plan,w,s=setup()
    for i in range(32):
        plan.observe(i*.02,s.actual_tcp.p,(direction*.04*i,0.,0.))
    rate=(direction*1.1,0,0,0,0,0)
    p=plan.plan(.62,.61,s.actual_q,s.target_q,rate)
    assert p and .014<=p.lead<=.200
    assert p.joints[1:]==s.actual_q[1:]
    assert direction*(p.joints[0]-s.actual_q[0])>0
    assert plan.plan(.78,.77,s.actual_q,s.target_q,rate) is None
    plan.release()
    assert plan.plan(.8,.79,s.actual_q,s.target_q,rate) is None


def test_no_extended_lead_for_mixed_motion_or_uncertain_joint_path():
    plan,w,s=setup()
    q=s.actual_q
    assert not plan.extended_arc(q,q,(q[0]+.30,q[1]+.003,*q[2:]))
    assert not plan.extended_arc(q,(q[0],q[1]+.002,*q[2:]),(q[0]+.30,*q[1:]))
    assert not plan.extended_arc(q,q,(q[0]+.70,*q[1:]))
    assert not plan.extended_arc(q,q,(float("nan"),*q[1:]))


def test_both_paths_must_pass_for_small_controller_tracking_difference():
    from candidates.field_glide import _CORNERS
    assert len(set(map(tuple,_CORNERS[:,1:])))==32
    plan,w,s=setup()
    q=s.actual_q
    end=(q[0]+.19,*q[1:])
    assert plan.extended_arc(q,(q[0]+.02,*q[1:5],q[5]+.002),end)
    assert not plan.extended_arc(q,(q[0]+.02,*q[1:5],q[5]+.011),end)
    assert not plan.extended_arc(q,q,(q[0]+.311,*q[1:]))


def test_only_lateral_motion_can_postpone_small_independent_debt():
    from candidates.field_glide import sweep_only
    assert sweep_only(.6,.055,.002)
    assert not sweep_only(.6,.055,.015)
    assert not sweep_only(.25,.060,0)
    assert not sweep_only(.12,.003,0)
    assert not sweep_only(.6,.09,0)
    assert not sweep_only(.6,.018,None)


@pytest.mark.parametrize("extension,step,extended",[(0.,.016,True),(.002,.016,True),(.020,.016,False),
                                                    (.002,.042,False)])  # arc touches box before shifted goal
@pytest.mark.parametrize("tcp_offset",[0.,.00002])
def test_field_transport_switches_back_to_ordinary_planning_and_release(extension,step,extended,tcp_offset):
    from candidates.field_session import FieldGlideSession
    from app.control.finite_position_types import PositionIntent
    old,_,_,sample,clock=rig()
    s=FieldGlideSession(old.adapter,old.binding,heartbeat=old.heartbeat,clock=clock.now_ns,
                        authorize=lambda:None,recorder=None)
    w=s.workspaces['side']
    sample.actual_qd=(1.1,0,0,0,0,0)
    old_p=sample.actual_tcp.p
    sample.actual_tcp=sample.actual_tcp.model_copy(update={'p':(*old_p[:2],old_p[2]+tcp_offset)})
    p=sample.actual_tcp.p
    for i in range(29):
        clock.advance_ms(20)
        s.offer(PositionIntent('xr-finite-test',1,i,clock.now_ns(),'held',(0.,0.,0.),
                              sweep=(i*step,extension*i/28,0.)))
    sample.captured_ns=clock.now_ns()
    aim=s.sweep_aim(w,sample,p,p)
    cap=s.tracking_lead(w,aim,p)
    cmd=s.next_command(w,aim,(),sample)
    if not extended:
        assert not s._arc and cap<=.060
    else:
        assert s._arc and cap==.200 and cmd and math.dist(p,cmd[0].p)>.060, (p,s._glide.goal,s._arc_goal)
        assert cmd[1][1:]==sample.actual_q[1:]
        assert math.hypot(*s._glide.goal[:2])-math.hypot(*p[:2])==pytest.approx(extension)
    clock.advance_ms(20)
    s.offer(PositionIntent('xr-finite-test',1,29,clock.now_ns(),'release',(0.,0.,0.)))
    assert s._glide is None and not s._arc and s.next_command(w,aim,(),sample) is None
