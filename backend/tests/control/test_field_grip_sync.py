"""Real transport timing, in-memory clock and no robot or network access."""
import asyncio
import os
from types import SimpleNamespace as NS

import pytest

from app.control.finite_position_types import PositionIntent
from tests.control.test_ar60 import rig
if os.environ.get('FIELD_TEST_PACKAGE'):
    from app.v11.field_session import FieldGlideSession
else:
    from candidates.field_session import FieldGlideSession


class Drive:
    def __init__(self,session_type=FieldGlideSession):
        old,_,_,self.sample,self.c=rig()
        self.events=[]
        old.adapter._schedule_sdk_diagnostic=self.events.append
        self.s=session_type(old.adapter,old.binding,heartbeat=lambda:self.frame,
                                 clock=self.c.now_ns,authorize=lambda:None,recorder=None)
        self.i=0
        self.client=0
        self.packet(20,0.)
        self.packet(20,.03)
        self.s.phase='executing'
        self.s.tracking=True
        self.s.adapter.position_busy=True
        self.p=self.sample.actual_tcp.p
        self.w=self.s.workspaces['side']
        self.aim()
        self.old=self.s.gate.latest

    def aim(self):
        return self.s.sweep_aim(self.w,self.sample,self.p,self.p)

    def beat(self,elapsed,client=20,step=1,valid=True):
        self.c.advance_ms(elapsed)
        self.client+=client
        self.i+=step
        self.frame=NS(received_ns=self.c.now_ns(),frame=NS(session_id='quest-test',seq=self.i,
            client_mono_ms=self.client,tracking_valid=valid,visibility='visible',
            right=NS(grip=False,trigger=0.)))

    def push(self,yaw,seq=None):
        self.s.offer(PositionIntent('xr-finite-test',1,self.i if seq is None else seq,
            self.c.now_ns(),'release' if yaw is None else 'held',(0.,)*3,
            sweep=None if yaw is None else (yaw,0.,0.)))

    def packet(self,elapsed,yaw,**kw):
        self.beat(elapsed,**kw)
        self.push(yaw)


def test_gap_never_authorizes_old_input_or_burst_and_reanchors_fresh_hand():
    x=Drive()
    s=x.s
    x.c.advance_ms(104)
    s.check()
    assert not s._motion_intent_current(x.old)
    x.packet(6,.20)
    assert not s._motion_intent_current(s.gate.latest)
    x.packet(1,.21)
    assert not s._motion_intent_current(s.gate.latest)
    x.packet(9,.22)
    assert s._motion_intent_current(s.gate.latest)
    assert not s._motion_intent_current(x.old)
    assert s.tracking and not s.short_input_gap
    assert x.aim()==pytest.approx(x.p)
    x.packet(20,.235)
    assert x.w.heading(x.aim())-x.w.heading(x.p)==pytest.approx(.015)
    assert not s.steps


def test_grip_pair_can_arrive_between_heartbeat_and_expiry_check():
    x=Drive()
    x.beat(101)
    x.s.check()
    x.push(.04)
    x.packet(4,.05)
    x.packet(14,.06)
    assert x.s._motion_intent_current(x.s.gate.latest)


@pytest.mark.parametrize('release_first',[True,False])
def test_release_during_wait_never_restores_grip(release_first):
    x=Drive()
    if not release_first:
        x.packet(115,.055)
    x.packet(112 if release_first else 12,None)
    assert x.s.gate.released and not x.s.tracking
    assert not x.s._motion_intent_current(x.old)
    with pytest.raises(ValueError):
        x.packet(20,.06)


@pytest.mark.parametrize('first',[False,True])
def test_deadline_is_fixed_even_after_one_new_held_input(first):
    x=Drive()
    if first:
        x.packet(120,.06)
    x.c.advance_ms(60 if first else 180)
    with pytest.raises(ValueError,match='position_input_expired'):
        x.s.check()
    assert x.s.short_input_gap and not x.s.tracking
    with pytest.raises(ValueError):
        x.packet(1,.07)


@pytest.mark.parametrize('change',[dict(step=2),dict(client=110),dict(valid=False),dict(client=0)])
def test_missing_or_invalid_xr_cannot_bridge(change):
    x=Drive()
    x.beat(115,**change)
    with pytest.raises(ValueError):
        x.push(.06)
    assert x.s.gate.latest is x.old


def test_revocation_during_wait():
    x=Drive()
    x.packet(110,.06)
    x.s.closed=True
    with pytest.raises(ValueError,match="revoked"):
        x.packet(20,.08)


@pytest.mark.asyncio
async def test_slot_wait_processes_release_without_a_second_motion():
    x=Drive()
    x.beat(101)
    asyncio.get_running_loop().call_soon(x.push,None)
    await x.s.synchronize_grip()
    assert x.s.gate.released and not x.s.tracking and not x.s.steps


def test_recovery_does_not_shorten_or_resend_an_inflight_goal_with_stationary_hand():
    x=Drive()
    x.s.motion_id=x.sample.running_motion=123
    x.sample.motion_state='RUNNING'
    previous=x.w.advance(x.p,(0.,)*3,(0.,0.,.035))
    x.packet(103,.16)
    x.packet(10,.17)
    x.packet(10,.18)
    x.packet(10,.19)
    for _ in range(3):
        x.packet(20,.19)
        x.s.sweep_aim(x.w,x.sample,x.p,previous)
        assert not x.s._sweep_target_changed(x.p,previous,x.p,previous,allow_fine=True)
    x.packet(20,.22)
    x.s.sweep_aim(x.w,x.sample,x.p,previous)
    assert x.s._sweep_target_changed(x.w.advance(previous,(0.,)*3,(.03,0.,0.)),
                                    previous,previous,x.p,allow_fine=True)


def test_sync_requires_held_and_not_just_a_healthy_headset():
    x=Drive()
    x.beat(109)
    x.s.check()
    x.beat(20)
    with pytest.raises(ValueError,match='position_input_expired'):
        x.s.check()
    assert x.s.short_input_gap and not x.s.tracking


def test_bad_grip_sequence_cannot_be_followed_by_a_recovery():
    x=Drive()
    x.beat(119)
    with pytest.raises(ValueError):
        x.push(.04,seq=10)
    with pytest.raises(ValueError):
        x.packet(20,.05)
    assert x.s.short_input_gap


def test_pending_pair_blocks_planning_and_writes_even_if_hand_offset_is_identical():
    x=Drive()
    x.packet(108,.03)
    x.packet(1,.03)
    assert not x.s._motion_intent_current(x.old)
    x.packet(11,.03)
    assert x.s._motion_intent_current(x.s.gate.latest)
    assert not x.s._motion_intent_current(x.old)


# Dec 28. Only timing offsets in ms, no recorded poses. The original log
# has no accepted held inputs after each cut. Continuations are synthetic.
# grip age, headset age, arrival interval, XR interval, written steps
WINDOWS=[
    (102.2263,6.4259,96.4708,22.358,6),
    (134.0209,2.6368,131.5133,20.839,65),
    (107.4542,111.6045,111.9218,22.763,40),
    (103.2024,5.2048,99.5791,23.173,1),
    (99.7515,100.0639,100.4447,26.544,30),
    (100.2893,101.3805,101.7984,21.755,2),
    (111.5493,111.9662,159.0322,20.694,0),
    (131.1646,17.498,114.5936,21.209,20),
]


@pytest.mark.parametrize('window',WINDOWS)
@pytest.mark.parametrize('case',['original','no_evidence','release','paired'])
def test_field_windows(window,case):
    from app.control.real_arm_sweep import RealTowardJSweepSession
    age,head,interval,client,steps=window
    x=Drive()
    # Reconstruct which headset message had arrived at the decision.
    newer=head<50
    offset=(head+interval if newer else head)-age
    x.beat(20)
    x.c.advance_ms(offset)
    x.push(.05)
    last=x.s.gate.latest
    x.s.steps=steps
    x.s.adapter.position_busy=bool(steps)
    if newer:
        x.beat(interval-offset,client)
        x.c.advance_ms(head)
    else:
        x.c.advance_ms(age)
    if case=='original':
        if steps:
            with pytest.raises(ValueError,match='position_input_expired'):
                RealTowardJSweepSession.check(x.s)
        else:
            RealTowardJSweepSession.check(x.s)
            assert x.s.phase=='hold'
        return
    x.s.check()
    assert x.s.tracking and not x.s._motion_intent_current(last)
    if case=='no_evidence':
        x.c.advance_ms(181-max(age,head))
        if steps:
            with pytest.raises(ValueError,match='position_input_expired'):
                x.s.check()
        else:
            x.s.check()
            assert x.s.phase=='hold'
        return
    if not newer:
        x.beat(interval-head,client)
    if case=='release':
        x.push(None)
        assert not x.s.tracking and x.s.gate.released
        return
    x.push(.11)
    assert not x.s._motion_intent_current(last)
    # Controlled catch-up, 20 ms of XR time per packet, 3 ms at host.
    for i in range(1,8):
        x.packet(3,.11+i*.001)
        if x.s._motion_intent_current(x.s.gate.latest):
            break
    assert x.s.tracking and x.s._motion_intent_current(x.s.gate.latest)
    assert not x.s._motion_intent_current(last)
    assert not x.s.grip_slot_ready(NS(captured_ns=last.received_ns))
    assert x.s.grip_slot_ready(NS(captured_ns=x.c.now_ns()))
    assert x.aim()==pytest.approx(x.p)
    assert x.s.steps==steps
    x.packet(20,.135)
    assert x.w.heading(x.aim())>x.w.heading(x.p)
