"""Offline RC integration. Inputs include measured timing and joint deltas, no site secrets."""
import os
import pytest
from types import SimpleNamespace as NS
from tests.control.test_field_grip_sync import Drive

if not os.environ.get('FIELD_TEST_PACKAGE'):
    pytest.skip('requires assembled release candidate',allow_module_level=True)
from app.v11.field_session import DirectFieldSession
from app.v11.field_transition import transverse_pending, claw_readout
from app.schemas.messages import FinitePositionInputMessage

def test_mixed_task_2593_must_not_be_frozen_by_pivot():
    from math import radians
    x=NS(actual_q=(0.,)*6, target_q=(0.,)*6,actual_qd=(0.,)*6,target_qd=(0.,)*6)
    last=tuple(map(radians,[-4.2,-1.74,3.44,-1.79,.02,-.18]))
    assert transverse_pending(x,last)
    x.actual_q=x.target_q=last
    assert not transverse_pending(x,last)
    x.target_qd=(1.,0.,.13,0.,0.,0.)
    assert transverse_pending(x,last)
    x.target_qd=(1.,0.,0.,0.,0.,0.)
    assert not transverse_pending(x,(.5,*last[1:]))


@pytest.mark.parametrize('gap',[181,183,199])
def test_late_paired_xr_recovers_without_issuing_a_stale_command(gap):
    d=Drive(DirectFieldSession)
    d.sample.captured_ns=d.old.received_ns
    d.beat(gap-2,client=24)
    d.c.advance_ms(2)
    d.push(.04)
    assert d.s._sync.deadline and not d.s.grip_slot_ready(d.sample)
    for i in range(1,10):
        d.packet(3,.04+i*.001,client=21)
        if d.s._sync.deadline is None:break
    assert d.s.tracking and d.s._sync.deadline is None
    assert not d.s._motion_intent_current(d.old)
    assert not d.s.grip_slot_ready(d.sample) and not d.s.steps


def test_claw_no_false_confirmation():
    a=NS(_snapshot=NS(claw_hold_on=True,claw_amplitude_percent=45,captured_ns=1,claw_request_id='old'),
         _rc_claw_ack=('new',.9))
    assert claw_readout(a,10)['claw_hold_on'] is None
    a._snapshot.claw_request_id='new'
    assert claw_readout(a,10)['claw_hold_on'] is True
    assert claw_readout(a,10)['claw_target']==.9
    assert claw_readout(a,100_000_001)['claw_hold_on'] is None
    a._snapshot=None
    assert claw_readout(a,10)['claw_sample_age_ms'] is None


def test_switch_does_not_bypass_guard_when_in_flight():
    d=Drive(DirectFieldSession)
    d.s._transition_goal=(0.,0.,0.,.7,0.,0.)
    d.s.aim_kind='pivot'
    assert d.s.defer_transfer(d.sample)
    d.s.aim_kind='spatial'
    assert not d.s.defer_transfer(d.sample)


def test_active_reversal_limits_the_actual_solver_not_just_the_preview():
    import math
    d=Drive(DirectFieldSession)
    d.w.lower=d.w._command_lower=(-1.,-1.,d.w.lower[2])
    d.w.upper=d.w._command_upper=(1.,1.,d.w.upper[2])
    d.packet(20,.9)
    aim=d.aim()
    assert d.s._arc
    d.sample.captured_ns=d.c.now_ns()
    d.s._glide.endpoint.retreating=True
    result=d.s.next_command(d.w,aim,None,d.sample)
    assert result and .001<math.dist(result[0].p,d.p)<=.018001


def test_unpaired_heartbeat_and_late_grip_cannot_move_the_deadline():
    d=Drive(DirectFieldSession)
    d.beat(181)
    with pytest.raises(ValueError):
        d.s.check()
    assert not d.s.steps
    d=Drive(DirectFieldSession)
    d.beat(198)
    d.c.advance_ms(2)
    with pytest.raises(ValueError):
        d.push(.04)
    assert not d.s.steps


def test_reversing_must_not_reopen_a_long_forward_step():
    d=Drive(DirectFieldSession)
    d.s._arc=True
    d.s._glide.endpoint.retreating=True
    assert d.s.tracking_lead(d.w,d.p,d.p)<=.018


def test_fixed_endpoint_does_not_accumulate_pressure_at_the_reserved_floor():
    from app.control.real_arm_sweep import SiteArmSweepWorkspace, SWEEP_EDGE_RESERVE_M
    from app.v11.direct_follow import FixedEndpoint
    p=(-.4,0.,.3)
    w=SiteArmSweepWorkspace(p,0.,(-.6,-.55,.2),(.2,.55,.5),edge_reserve_m=SWEEP_EDGE_RESERVE_M)
    e=FixedEndpoint()
    goal=e.advance(w,p,p,(0.,0.,0.))
    for hand in ((0.,0.,-.12),(.25,0.,-.15)):
        goal=e.advance(w,goal,goal,hand)
        assert goal[2]==pytest.approx(.204) and w.contains_feedback(goal)
    assert w.heading(goal)==pytest.approx(.25)
    back=e.advance(w,goal,goal,(.25,0.,-.14))
    assert back[2]==pytest.approx(.214)
    assert not w.contains_feedback((*back[:2],.19999))


def test_negative_spin_cannot_mix_with_translation():
    msg=dict(v=1,type='finite_position_input',session_id='xr-finite-test',generation=1,seq=1,kind='held',vector=[0,0,0],spin=-1)
    assert FinitePositionInputMessage(**msg,relative_sweep=[0,0,0]).spin==-1
    with pytest.raises(ValueError):
        FinitePositionInputMessage(**msg,relative_sweep=[.1,0,0])
