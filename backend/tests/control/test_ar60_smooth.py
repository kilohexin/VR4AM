"""Offline planner and lifecycle checks for the isolated smooth trial."""
import math
import pytest
from app.control.ar60_smooth import SmoothSweepSession, distance_budget
from app.control.finite_position_types import PositionIntent
from tests.control.test_ar60 import rig

def setup(bend=.8):
    original,_,w,q,c=rig(bend=bend)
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

@pytest.mark.parametrize("bend", [1., 1.2])
@pytest.mark.parametrize("sign", [-1, 1])
def test_pure_sweep_fallback_tapers_without_a_step_down_then_up(bend, sign):
    s, offer, w, k, _ = setup(bend)
    p, base = k.actual_tcp.p, k.actual_q
    r = math.hypot(*p[:2])
    delta = (sign*.140/r, 0, 0)
    goal = w.advance(p, (0,0,0), delta)
    for i in range(2, 27):
        offer(i, delta)
    # Fixed hand target, prescribed feedback advancing 1 mm every 100 ms.
    # Compare planner continuity, not a simulated controller's dynamics.
    lengths = []
    previous = p
    for step in range(75):
        for i in range(5):
            offer(27+step*5+i, delta)
        k.actual_q = k.target_q = (base[0]+sign*step*.001/r, *base[1:])
        k.actual_qd = (sign*.010/r, 0,0,0,0,0)
        pos, quat = s.adapter.position_model.forward(k.actual_q)
        k.actual_tcp = k.actual_tcp.model_copy(update={'p': pos, 'q': quat})
        aim = s.sweep_aim(w, k, goal, previous)
        target, joints = s.next_command(w, aim, None, k)
        previous = target.p
        length = math.dist(pos, target.p)
        assert length <= s.tracking_lead(w, aim, pos)+1e-9
        assert 0 < sign*(joints[0]-k.actual_q[0]) <= .10+1e-9
        assert joints[1:] == k.actual_q[1:]
        lengths.append(length)
    assert min(.060, .10*r)-.0001 <= max(lengths) <= .060
    assert all(-1e-9 <= a-b <= .001 for a,b in zip(lengths, lengths[1:]))
    offer(500, None)
    assert s.next_command(w, goal, None, k) is None

def test_extending_diagonal_demand_does_not_collapse_to_half_a_step():
    s, offer, w, k, clock = setup()
    p = k.actual_tcp.p
    lengths = []
    for i in range(1, 36):
        delta = (i*.0015, i*.003, i*.0001)
        offer(i+1, delta)
        if i%5:
            continue
        goal = w.advance(p, (0,0,0), delta)
        aim = s.sweep_aim(w, k, goal, None)
        target, joints = s.next_command(w, aim, None, k)
        assert math.dist(p,target.p) <= s.tracking_lead(w,aim,p)+1e-9
        assert max(abs(a-b) for a,b in zip(joints,k.actual_q)) <= .10
        assert w.contains_feedback(target.p)
        lengths.append(math.dist(p,target.p))
    assert max(a-b for a,b in zip(lengths,lengths[1:])) < .001
    assert min(lengths[1:]) > .017

def test_expiry_during_planning_cannot_return_an_old_solution(monkeypatch):
    s, offer, w, k, clock = setup()
    goal = w.advance(k.actual_tcp.p, (0,0,0), (.4,0,0))
    original = s.goal_joints
    def slow(*args):
        result = original(*args)
        clock.advance_ms(101)
        return result
    monkeypatch.setattr(s, 'goal_joints', slow)
    assert s.next_command(w,goal,None,k) is None

@pytest.mark.parametrize("block", ["decline","reverse","late","braking"])
def test_mixed_axis_refinement_keeps_existing_solution_or_revokes_it(monkeypatch, block):
    s, offer, w, k, clock = setup()
    p = k.actual_tcp.p
    for i in range(1,16):
        delta = (i*.0015, i*.003, i*.0001)
        offer(i+1,delta)
    goal = w.advance(p,(0,0,0),delta)
    aim = s.sweep_aim(w,k,goal,None)
    if block == "braking":
        s.aim_kind = "pivot"
    if block == "reverse":
        k.actual_qd = (-.55,0,0,0,0,0)
    original = s.goal_joints
    attempts = []
    def checked(workspace,target,sample):
        attempts.append(math.dist(p,target.p))
        if len(attempts)>3:
            if block == "late":
                clock.advance_ms(101)
            if block == "decline":
                return None
        return original(workspace,target,sample)
    monkeypatch.setattr(s,'goal_joints',checked)
    command = s.next_command(w,aim,None,k)
    assert len(attempts) == (4 if block in ('late','decline') else 3)
    if block == 'late':
        assert command is None
    else:
        assert math.dist(p,command[0].p)==pytest.approx(attempts[2])
