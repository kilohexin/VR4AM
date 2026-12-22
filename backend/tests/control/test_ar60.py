"""AR60 local-only tests. No SDK import or connection."""
import math
from types import SimpleNamespace as NS
from dataclasses import replace
import pytest
from app.control.finite_position_types import PositionIntent
from app.control.real_arm_sweep import RealTowardJSweepSession
from app.control.ar60 import RealSweep60Session
from app.commissioning.finite_position_site import MdhPositionModel
from app.robots.finite_position_web import RealFinitePositionAdapter
from app.schemas.messages import Pose
from tests.robots.test_finite_position_web import profile

def rig(dynamic=True,bend=.8):
    settings, _, clock = profile()
    q=(.37,bend,-2*bend,bend,math.pi/2,0.)
    settings=replace(settings,expected_tcp=replace(settings.expected_tcp,x=.010,y=-.015,z=.21),
                     control=replace(settings.control,max_joint_speed_radps=1.5,max_joint_acceleration_radps2=5.))
    model=MdhPositionModel.from_settings(settings)
    p,o=model.forward(q)
    settings=replace(settings,teleop_ready_q=q,startup_tcp_min_m=tuple(x-.3 for x in p),
                     startup_tcp_max_m=tuple(x+.3 for x in p))
    async def never(ip):
        raise AssertionError('no SDK')
    a=RealFinitePositionAdapter(settings,client_factory=never,position_model=model,authorize=lambda:None,
        allow_vr=True,arm_sweep=True,continuous_sweep=True,grasp_controls=True,clock=clock.now_ns,sleep=clock.sleep)
    a._position_health=lambda b:None
    a.ar60_enabled=dynamic
    beat=lambda:NS(received_ns=clock.now_ns(),frame=NS(session_id='quest-test',visibility='visible',tracking_valid=True))
    cls=RealSweep60Session if dynamic else RealTowardJSweepSession
    s=cls(a,NS(generation=1),heartbeat=beat,recorder=None,clock=clock.now_ns,authorize=lambda:None)
    sample=NS(actual_tcp=Pose(p=p,q=o),actual_q=q,target_q=q,actual_qd=(.55,0,0,0,0,0),target_qd=(.52,0,0,0,0,0))
    def frame(yaw,i):
        clock.advance_ms(20)
        s.offer(PositionIntent('xr-finite-test',1,i,clock.now_ns(),'held' if yaw is not None else 'release',
            (0.,0.,0.),sweep=(yaw,0.,0.) if yaw is not None else None))
    return s,frame,s.workspaces['side'],sample,clock

@pytest.mark.parametrize('sgn',[1,-1])
@pytest.mark.parametrize('dynamic',[True,False])
def test_frozen_and_fast_have_different_reachable_goals(sgn,dynamic):
    s,frame,w,q,c=rig(dynamic)
    p=q.actual_tcp.p
    for i in range(21):frame(sgn*i*.02,i)
    des=w.advance(p,(0,0,0),(sgn*.4,0,0))
    cap=s.tracking_lead(w,des,p)
    assert cap==pytest.approx(.060 if dynamic else .018)
    tcp,j=s.next_command(w,des,(),q)
    assert abs(j[0]-q.actual_q[0])*math.hypot(*p[:2])==pytest.approx(cap,abs=1e-7)
    assert j[1:]==q.actual_q[1:] and w.contains_feedback(tcp.p)
    assert math.dist(tcp.p,s.adapter.position_model.forward(j)[0])<5e-5
    assert s.tracking_lead(w,w.advance(p,(0,0,0),(0,0,.08)),p)==pytest.approx(.014)
    assert s.tracking_lead(w,w.advance(p,(0,0,0),(0,.08,0)),p)==pytest.approx(.014)
    assert s.tracking_lead(w,w.advance(p,(0,0,0),(sgn*.4,.02,0)),p)<=.040
    frame(None,21)
    assert s.tracking_lead(w,des,p)<=.018001
    frame(0.,22)
    assert s.tracking_lead(w,des,p)<=.018001

def test_reversal_in_site_frame_and_taper():
    s,frame,w,q,c=rig()
    p=q.actual_tcp.p
    radius=math.hypot(*p[:2])
    def arc(t):return w.advance(p,(0,0,0),(t,0,0))
    for i in range(26):frame(.012*i,i)
    for i in range(1,7):frame(.30+.0013*i,25+i)
    s.mailbox=NS(final_pose=NS(p=arc(.025/radius)),release=lambda:None)
    assert s.tracking_lead(w,arc(.045/radius),p)==pytest.approx(.035)
    frame(.30,32)
    prev,des=arc(.02/radius),arc(.07/radius)
    assert s.sweep_aim(w,q,des,prev)==des
    frame(.28,33)
    aim=s.sweep_aim(w,q,des,prev)
    assert -.018001<=w.heading(aim)*radius<-.0039
    assert math.hypot(*aim[:2])==pytest.approx(radius) and aim[2]==p[2]
    assert s._sweep_target_changed(aim,prev,des,arc(.09/radius),allow_fine=True)
    assert not s._sweep_target_changed(arc(.04/radius),prev,des,arc(.09/radius),allow_fine=True)
    assert s.tracking_lead(w,des,p)==pytest.approx(.001)
    frame(None,34)
    assert s.sweep_aim(w,q,des,prev)==des

def test_edge_and_bad_feedback_do_not_extend():
    s,frame,w,q,c=rig(bend=1.2)
    p=q.actual_tcp.p
    for i in range(21):frame(.02*i,i)
    des=w.advance(p,(0,0,0),(.4,0,0))
    _,extended=s.next_command(w,des,(),q)
    assert .1 < abs(extended[0]-q.actual_q[0]) <=.150 and extended[1:]==q.actual_q[1:]
    q.target_q=(q.actual_q[0],q.actual_q[1]+.001,*q.actual_q[2:])
    _,j=s.next_command(w,des,(),q)
    if math.hypot(*p[:2])<.60:
        assert abs(j[0]-q.actual_q[0])<=.1
    c.advance_ms(100)
    assert s.tracking_lead(w,des,p)<=.018001



@pytest.mark.parametrize('sign',[-1,1])
def test_near_lateral_real_input_keeps_intent_and_catches_up(sign):
    s,frame,w,q,c=rig()
    p=q.actual_tcp.p
    for i in range(21):
        c.advance_ms(20)
        s.offer(PositionIntent('xr-finite-test',1,i,c.now_ns(),'held',(0.,0.,0.),sweep=(sign*.02*i,.0001*i,-.0001*i)))
    requested=w.advance(p,(0,0,0),(sign*.4,.002,-.002))
    aim=s.sweep_aim(w,q,requested,p)
    goal,j=s.next_command(w,aim,(),q)
    assert .059<math.dist(goal.p,p)<=.060 and j[1:]==q.actual_q[1:]
    assert s.gate.latest.sweep[2]==-.002 and requested[2]<p[2]
    larger=w.advance(p,(0,0,0),(sign*.4,0.,.005))
    assert s.sweep_aim(w,q,larger,p)==larger
    assert s.tracking_lead(w,larger,p)<=.04
    frame(sign*.4,21)
    assert s.sweep_aim(w,q,requested,p)==requested
    frame(None,22)
    assert s.sweep_aim(w,q,requested,p)==requested
def test_stable_hand_offsets_not_dropped_when_speed_falls():
    s,frame,w,q,c=rig()
    p=q.actual_tcp.p
    for i in range(21):frame(.02*i,i)
    goal=w.advance(p,(0,0,0),(.38,.001,-.001))
    a=s.sweep_aim(w,q,goal,p)
    assert a!=goal
    frame(.4,22)
    assert s.sweep_aim(w,q,goal,p)==goal
    assert s.tracking_lead(w,goal,p)<.018001
    frame(None,23)
    assert not s._adaptive.history and not s._adaptive.samples

def test_same_frame_near_edge_and_mixed_motion_cannot_take_long_arc():
    s,frame,w,q,c=rig()
    p=q.actual_tcp.p
    for i in range(21):frame(.02*i,i)
    near=w.advance(p,(0,0,0),(.025,0.,.003))
    assert s.sweep_aim(w,q,near,p)==near
    assert s.aim_kind=='normal'
    # Make a prospective X face intersect the projected fast arc.
    limit=w.advance(p,(0,0,0),(.2,0,0))
    w._command_upper=(limit[0],*w._command_upper[1:])
    desired=w.advance(p,(0,0,0),(.4,.002,.001))
    assert w.clearance(desired)>=-1e-10
    cmd=s.next_command(w,s.sweep_aim(w,q,desired,p),(),q)
    assert cmd and w.clearance(cmd[0].p)>=-1e-10
    inward=w.advance(desired,(.4,.002,.001),(.39,.002,.001))
    assert w.heading(inward)<w.heading(desired)


@pytest.mark.parametrize('radius', [.403, .683])
def test_guard_math_matches_docker_reference(radius):
    """Golden outputs from the independent Docker taper and speed_brake on synthetic inputs."""
    from app.control.ar60 import TaperLead, braking_offset
    a = TaperLead()
    expected = {3:.018, 5:.0245625, 8:.0467109375, 11:.060, 16:.060, 20:.060, 26:.060, 33:.060}
    for i in range(36):
        t = i * 20_000_000
        yaw = .013 * min(i, 17) + .001 * max(0, i - 17)
        a.observe(t, yaw)
        a.previous_heading, a.desired_heading = yaw - .018 / radius, yaw
        if i in expected:
            assert a.lateral_limit(radius,.2,yaw-.2,t) == pytest.approx(expected[i])
            assert a.lateral_limit(radius,-.2,yaw+.2,t) == pytest.approx(.018)
    for speed, offsets in [(-.6, (0.,.00683,.018)), (-.05, (0.,0.,0.)),
                           (.2, (-.002732,0.,0.)), (.5, (-.017075,0.,0.))]:
        actual = [braking_offset(speed,speed,.683,5.,d,speed*.2) for d in (-.08,.01,.04)]
        assert actual == pytest.approx(offsets)
