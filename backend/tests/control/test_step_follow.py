"""Offline step admission, Grip continuity and release fences."""
import math
import os
from dataclasses import replace
import pytest
from tests.control.test_field_grip_sync import Drive

if os.environ.get('FIELD_TEST_PACKAGE'):
    from app.v11.field_session import DirectFieldSession
else:
    from candidates.field_session import DirectFieldSession


def start():
    d=Drive(DirectFieldSession)
    d.sample.captured_ns=d.c.now_ns()
    return d


def live(d,goal=None):
    if goal is None:
        goal=d.w.advance(d.p,(0.,)*3,(.02,0.,0.))
    return d.s.step_current(d.old,d.sample,goal,{})


def test_fixed_origin_is_retained_but_a_large_first_sweep_is_staged():
    d=start()
    d.w.lower=d.w._command_lower=(-1.,-1.,d.w.lower[2])
    d.w.upper=d.w._command_upper=(1.,1.,d.w.upper[2])
    origin=d.s._glide.endpoint.origin
    d.packet(20,.9)
    aim=d.aim()
    d.sample.captured_ns=d.c.now_ns()
    result=d.s.next_command(d.w,aim,None,d.sample)
    assert result and .01<math.dist(result[0].p,d.p)<=.060001
    assert d.s._glide.endpoint.origin==origin
    assert d.w.heading(d.s._glide.goal)-d.w.heading(origin)==pytest.approx(.9)


def test_still_applicable_step_survives_newer_same_direction_pairs():
    d=start()
    d.packet(15,.031)
    d.packet(15,.034)
    assert live(d)
    assert d.s.gate.latest.sweep[0]==.034 and not d.s.steps
    d.c.advance_ms(70)
    assert not live(d)


def test_projection_time_does_not_renew_a_lease():
    d=start()
    d.packet(90,.031)
    check=d.s._step_conflict
    def slow(*args):
        reason=check(*args)
        d.c.advance_ms(10)
        return reason
    d.s._step_conflict=slow
    assert not live(d)


def test_identical_updates_do_not_invalidate_a_checked_mixed_waypoint():
    d=start()
    d.packet(12,.030)
    assert live(d,d.w.advance(d.p,(0.,)*3,(.010,0.,.004)))


@pytest.mark.parametrize('action',['reverse','release','back_then_forward','unpaired',
                                    'old_sample','new_session','closed','overshoot','sideways'])
def test_step_rejects_wrong_way_expired_and_unpaired_updates(action):
    d=start()
    if action=='reverse': d.packet(15,.029)
    if action=='release': d.packet(15,None)
    if action=='back_then_forward':
        d.packet(10,.019)
        d.packet(10,.048)
    if action=='unpaired': d.beat(15)
    if action=='old_sample': d.sample.captured_ns-=100_000_000
    if action=='new_session': d.old=replace(d.old,session_id='xr-finite-other')
    if action=='closed': d.s.closed=True
    if action=='overshoot':
        d.packet(15,.031)
        assert not live(d,d.w.advance(d.p,(0.,)*3,(.04,0.,0.)))
        return
    if action=='sideways':
        d.beat(15)
        d.s.offer(replace(d.old,seq=d.i,received_ns=d.c.now_ns(),sweep=(.031,0.,.035)))
    assert not live(d)


@pytest.mark.parametrize('gap',[159,162,171,176])
def test_evidence_while_waiting_can_finish_catching_up_without_regrip(gap):
    d=start()
    origin=d.s._glide.endpoint.origin
    d.packet(gap,.04,client=20)
    for i in range(1,7):
        d.packet(5,.04+.001*i,client=22)
        assert not live(d)
    d.packet(10,.047,client=22)
    assert d.s.tracking and d.s._sync.deadline is None
    assert d.s.gate.latest.sweep[0]==.047
    assert not d.s.grip_slot_ready(d.sample)
    d.sample.captured_ns=d.c.now_ns()
    d.aim()
    assert d.s._glide.endpoint.origin==origin
    assert d.w.heading(d.s._glide.goal)-d.w.heading(origin)==pytest.approx(.047)
    assert not d.s.steps and not live(d)


@pytest.mark.parametrize('case',['silence','heartbeat','hard_end','release','bad_sequence'])
def test_pair_wait_never_renews_authority(case):
    d=start()
    if case=='heartbeat': d.beat(160)
    if case not in ('silence','heartbeat'):
        d.packet(160,.04)
    if case=='release':
        d.packet(26,None)
        assert d.s.gate.released and not d.s.tracking
    else:
        with pytest.raises(ValueError):
            if case=='bad_sequence':
                d.packet(30,.05,step=2)
            else:
                d.c.advance_ms({'silence':180,'heartbeat':20,'hard_end':80}[case])
                d.s.check()
    assert not live(d) and not d.s.steps
