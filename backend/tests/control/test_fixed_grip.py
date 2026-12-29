"""No SDK connection or robot configuration."""
import asyncio
from types import SimpleNamespace as NS

import pytest

from candidates.fixed_grip import FixedEndpoint, Release, Stable, ContinuousGrip, GripOwner
from candidates.docker_fixed_grip import planner, frame


def test_fixed_origin_not_measured_or_last_target_on_reversal():
    w=NS(heading=lambda p:p[0],advance=lambda origin,zero,hand:tuple(a+b for a,b in zip(origin,hand)))
    endpoint=FixedEndpoint()
    for actual,hand in [(0,0),(.2,1.),(.3,.8),(.5,.8),(.6,-.1)]:
        p=(actual,0,0)
        assert endpoint.advance(w,p,p,(hand,0,0))[0]==pytest.approx(hand)


def test_gap_pauses_then_reuses_original_grip_and_requires_fresh_sample():
    pl,ready=planner()
    p=pl.model.forward(ready)[0]
    c=ContinuousGrip(pl)
    for i,ms in enumerate([0,20,40,60]):
        c.input(*frame(i,ms,(i*.2,0,0),ms),p)
    assert not c.fresh(.162,.161)
    c.input(*frame(4,165,(.65,0,0),110),p)
    assert not c.fresh(.166,.166)
    c.input(*frame(5,180,(.7,0,0),132),p)
    assert not c.fresh(.182,.174)
    assert c.fresh(.182,.181)
    assert pl.w.heading(pl.goal)-pl.w.heading(p)==pytest.approx(.7)


@pytest.mark.parametrize('delay',[0,.045])
def test_one_stop_late_reply_and_duplicate_release(delay):
    async def run():
        sent=[]
        async def send():
            sent.append(1)
            await asyncio.sleep(delay)
        async def verify():
            await asyncio.sleep(.015)
        r=Release(send,verify,soft=.01,hard=.15)
        a=r.start()
        duplicate=r.start()
        duplicate.cancel()
        await asyncio.sleep(.025)
        if delay:
            assert not r.ready
        await a
        assert r.ready and sent==[1] and r.late==bool(delay)
    asyncio.run(run())


@pytest.mark.parametrize('error',['missing','failure','unsettled'])
def test_unknown_never_rearms_or_retries(error):
    async def run():
        async def send():
            if error=='missing':
                await asyncio.sleep(.15)
            if error=='failure':
                raise TimeoutError()
        async def verify():
            if error=='unsettled':
                raise ValueError('moving')
        r=Release(send,verify,soft=.005,hard=.04)
        first=r.start()
        with pytest.raises(RuntimeError,match='stop_unverified'):
            await first
        with pytest.raises(RuntimeError,match='stop_unverified'):
            await r.start()
        assert not r.ready
    asyncio.run(run())


def test_idle_requires_stable_window_and_new_samples():
    s=Stable()
    def check(t,x=0,v=0):
        return s.add(t,True,[x]*6,[v]*6,[0]*6,(x,0,0))
    assert not check(0) and not check(.1)
    assert not check(.2,v=.03) and not check(.3)
    assert not check(.4,.002)
    for t in (.45,.5,.55,.6,.65):
        assert not check(t,.002)
    assert check(.71,.002)


def test_release_during_write_blocks_duplicate_targets_then_requires_new_zero():
    async def run():
        pl,ready=planner()
        p=pl.model.forward(ready)[0]
        owner=GripOwner()
        zero=frame(0,0,(0.,)*3,0)
        c=owner.begin(pl,*zero,p)
        c.input(*frame(1,20,(.2,0,0),20),p)
        events=[]
        reply=asyncio.Event()
        async def write(proposal):
            events.append('towardj')
            await reply.wait()
            events.append('returned')
            return 1
        async def stop():
            events.append('stop')
            await asyncio.sleep(.01)
        async def verify():
            events.append('verified')
        def send():
            return c.dispatch(.02,ready,ready,[0]*6,lambda:.03,write)
        job=asyncio.create_task(send())
        await asyncio.sleep(0)
        first=c.release(stop,verify)
        second=c.release(stop,verify)
        with pytest.raises(ValueError,match='wait_for_verified_release'):
            owner.begin(pl,*zero,p)
        await send()
        assert events==['towardj']
        reply.set()
        await asyncio.gather(job,first,second)
        assert events==['towardj','returned','stop','verified']
        with pytest.raises(ValueError,match='grip_zero_required'):
            owner.begin(pl,*frame(2,60,(.1,0,0),60),p)
        again=owner.begin(pl,*frame(3,80,(0.,)*3,80),p)
        await again.release(stop,verify)
        assert events.count('stop')==1
    asyncio.run(run())


@pytest.mark.parametrize('ms,seq',[(240,1),(115,3)])
def test_unproven_gap_cannot_move(ms,seq):
    pl,q=planner()
    p=pl.model.forward(q)[0]
    c=ContinuousGrip(pl)
    c.input(*frame(0,0,(0.,)*3,0),p)
    with pytest.raises(ValueError,match='expired'):
        c.input(*frame(seq,ms,(.2,0,0),60),p)
    assert not c.fresh(ms/1000,ms/1000)


def test_actual_one_second_receipt_threshold_is_not_a_latch():
    async def run():
        events=[]
        async def slow():
            events.append('enter')
            await asyncio.sleep(1.12)
            events.append('ack')
        async def verify():
            events.append('rest')
        r=Release(slow,verify)
        task=r.start()
        await asyncio.sleep(1.05)
        assert r.late and not r.ready and events==['enter']
        await task
        assert r.ready and events==['enter','ack','rest']
    asyncio.run(run())


def test_field_size_turn_during_pair_does_not_erase_owed_travel():
    # Reconstruct the 72.460 s hand angle and 3.89 degree adjustment,
    # expressed in a sector that contains both angles, not raw telemetry.
    import math
    pl,q=planner()
    origin=pl.w.point(math.radians(60),math.hypot(*pl.model.forward(q)[0][:2]),
                      pl.model.forward(q)[0][2])
    c=ContinuousGrip(pl)
    c.input(*frame(0,0,(0.,)*3,0),origin)
    for i in range(1,21):
        c.input(*frame(i,20*i,(-math.radians(131.25*i/20),0,0),20*i),origin)
    before=pl.w.heading(pl.goal)
    actual=pl.w.advance(origin,(0.,)*3,(-math.radians(16.96),0.,0.))
    for i,ms,client in [(21,510,470),(22,530,492)]:
        c.input(*frame(i,ms,(-math.radians(127.36),0,0),client),actual)
    assert math.degrees(pl.w.heading(pl.goal)-before)==pytest.approx(3.89)
    assert pl.endpoint.origin==pytest.approx(origin)


def test_timeout_after_motion_ack_cannot_arm_a_new_owner_grip():
    async def run():
        pl,q=planner()
        p=pl.model.forward(q)[0]
        owner=GripOwner()
        c=owner.begin(pl,*frame(0,0,(0.,)*3,0),p)
        c.issued=True
        async def send():
            pass
        async def bad_feedback():
            raise TimeoutError()
        with pytest.raises(RuntimeError,match='stop_unverified'):
            await c.release(send,bad_feedback)
        with pytest.raises(ValueError,match='wait_for_verified_release'):
            owner.begin(pl,*frame(1,500,(0.,)*3,500),p)
    asyncio.run(run())
