"""Same calibrated fixture and input transport as the packaged field session."""
import math
import os
import pytest
from tests.control.test_field_grip_sync import Drive

if os.environ.get('FIELD_TEST_PACKAGE'):
    from app.v11.field_session import DirectFieldSession
else:
    from candidates.field_session import DirectFieldSession


@pytest.mark.parametrize('edge',[False, True])
def test_pair_and_four_degree_correction_keep_original_endpoint(edge):
    d=Drive(DirectFieldSession)
    if not edge:
        # Synthetic wide lateral clearance to exercise a true 81 degree aim.
        d.w.lower=d.w._command_lower=(-1.,-1.,d.w.lower[2])
        d.w.upper=d.w._command_upper=(1.,1.,d.w.upper[2])
    for i in range(1,16):
        d.packet(20,math.radians(i*5.4))
        d.aim()
    origin=d.s._glide.endpoint.origin
    peak=d.s._glide.goal
    assert bool(d.w.at_limit(peak))==edge
    expected=d.w.advance(peak,(0.,)*3,(math.radians(-4),0.,0.)) if edge else d.w.advance(origin,(0.,)*3,(math.radians(77),0.,0.))
    d.c.advance_ms(104)
    d.s.check()
    assert not d.s._motion_intent_current(d.s.gate.latest)
    d.packet(6,math.radians(80),client=35)
    d.packet(13,math.radians(77),client=35)
    d.aim()
    for i in range(10):
        d.packet(20,math.radians(77))
        d.aim()
        assert d.s._glide.endpoint.origin==origin
        assert d.s._glide.goal==pytest.approx(expected)
    assert d.s._arc
    assert d.s.lead_profile=='v11-step-fixed-200-050'


def test_release_no_longer_depends_on_headset_age_but_checks_authority():
    d=Drive(DirectFieldSession)
    d.packet(20,None)
    d.c.advance_ms(162)
    d.s.check()
    d.s.closed=True
    with pytest.raises(ValueError):
        d.s.check()

def test_delayed_first_plan_keeps_zero_without_replaying_a_backlog():
    d=Drive(DirectFieldSession)
    d.packet(20,None)
    d.s.tracking=True
    d.packet(20,0.)
    for i in range(60):
        d.packet(20,.01*(i+1))
    d.aim()
    assert d.s.tracking
    assert d.s._glide.goal==pytest.approx(d.w.advance(d.p,(0.,)*3,(.60,0.,0.)))
    assert not d.s.steps


@pytest.mark.asyncio
async def test_held_edge_slide_can_reuse_exact_local_ik_but_never_stale_authority(monkeypatch):
    d=Drive(DirectFieldSession)
    s,x=d.s,d.sample
    s._arc=False
    s.aim_kind='spatial'
    x.actual_qd=x.target_qd=(0.,)*6
    aim=d.w.advance(d.p,(0.,)*3,(.09,0.,-.002))
    x.captured_ns=d.c.now_ns()-85_000_000
    result=(x.actual_tcp,tuple(x.actual_q))
    def slow(*args):
        d.c.advance_ms(18)
        return result
    monkeypatch.setattr(s,'next_command_at_slot',slow)
    assert await s.plan_at_slot(d.w,aim,None,x,d.c.now_ns()) is None
    assert d.events[-1]['reason']=='feedback'
    x.captured_ns=d.c.now_ns()
    monkeypatch.setattr(s,'next_command_at_slot',lambda *args: pytest.fail('duplicate geometry'))
    assert await s.plan_at_slot(d.w,aim,None,x,d.c.now_ns())==result
    key=s._geometry_key(d.w,aim,x)
    assert key!=s._geometry_key(d.w,d.p,x)
    x.target_qd=(.001,0,0,0,0,0)
    assert s._geometry_key(d.w,aim,x) is None
    d.packet(10,None)
    assert s._geometry_cache is None
    assert await s.plan_at_slot(d.w,aim,None,x,d.c.now_ns()) is None
