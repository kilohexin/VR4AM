"""Offline planner and lifecycle checks for the isolated smooth trial."""
import math
import pytest
from app.control.ar60_smooth import SmoothSweepSession, distance_budget
from app.control.finite_position_types import PositionIntent
from tests.control.test_ar60 import rig

def setup():
    original,_,w,q,c=rig()
    s=SmoothSweepSession(original.adapter,original.binding,heartbeat=original.heartbeat,recorder=None,
                         clock=c.now_ns,authorize=lambda:None)
    def offer(seq,delta):
        c.advance_ms(20)
        s.offer(PositionIntent('xr-finite-test',1,seq,c.now_ns(),'held' if delta is not None else 'release',
                 (0.,0.,0.),sweep=delta))
    offer(1,(0.,0.,0.))
    return s,offer,s.workspaces['side'],q,c

@pytest.mark.parametrize('delta',[(.4,0,0),(-.4,0,0),(0,.2,0),(0,-.2,0),(0,0,.2),(0,0,-.2),(.38,.07,.09)])
def test_still_hand_is_fresh_while_held_and_release_clears_everything(delta):
    s,offer,w,k,c=setup()
    p=k.actual_tcp.p
    goal=w.advance(p,(0.,0.,0.),delta)
    for i in range(2,27):
        offer(i,delta)
    aim=s.sweep_aim(w,k,goal,p)
    assert math.dist(p,aim)>.13
    assert s.tracking_lead(w,aim,p)==pytest.approx(.060)
    result=s.next_command(w,aim,None,k)
    assert result is not None
    target,joints=result
    assert math.dist(p,target.p)<=.06000001
    assert w.contains_feedback(target.p)
    assert max(abs(a-b) for a,b in zip(joints,k.actual_q))<=.15000001
    s.brake_ns=c.now_ns()
    s.brake_point=p
    s.carry=1
    offer(27,None)
    assert s.brake_ns is s.brake_point is None and s.carry==0 and not s.history
    assert s.next_command(w,aim,None,k) is None
    offer(28,(0.,0.,0.))
    assert s.tracking_lead(w,p,p)<=.018 and len(s.history)==1
    assert s._sweep_target_changed(p,p,p,p,allow_fine=True) is False

def test_no_new_target_from_stale_grip():
    s,offer,w,k,c=setup()
    p=k.actual_tcp.p
    delta=(.4,.1,.03)
    offer(2,delta)
    aim=s.sweep_aim(w,k,w.advance(p,(0,0,0),delta),p)
    c.advance_ms(100)
    assert not s._current_grip()
    assert s.next_command(w,aim,None,k) is None

def test_scalar_taper_never_exceeds_cap():
    values=[distance_budget(i*.0001) for i in range(2001)]
    assert min(values)==pytest.approx(.018)
    assert max(values)==pytest.approx(.060)
    assert values==sorted(values)

def test_direction_change_does_not_carry_extension_or_repeat_braking():
    s,offer,w,k,c=setup()
    p=k.actual_tcp.p
    goal=w.advance(p,(0,0,0),(.4,.1,0))
    for i in range(2,10):offer(i,(.4,.1,0))
    s.sweep_aim(w,k,goal,p)
    for i in range(10,15):offer(i,(.4-(i-9)*.02,.1,0))
    assert tuple(s.sweep_aim(w,k,goal,p))==tuple(p)
    assert s.aim_kind=='brake' and s.carry==0
    s.sweep_aim(w,k,goal,p)
    assert s.aim_kind=='wait_brake' and not s._sweep_target_changed(goal,p,goal,p,allow_fine=True)
