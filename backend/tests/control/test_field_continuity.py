"""V1.1 field regressions. All poses use the synthetic offset tool fixture."""
import math
from concurrent.futures import ThreadPoolExecutor
from threading import Event
import pytest
from candidates.field_session import FieldGlideSession
from app.control.finite_position_types import PositionIntent
from tests.control.test_ar60 import rig


def session():
    old, _, _, sample, clock = rig()
    old.adapter._schedule_sdk_diagnostic=lambda event: None
    s = FieldGlideSession(old.adapter, old.binding, heartbeat=old.heartbeat,
                          clock=clock.now_ns, authorize=lambda: None, recorder=None)
    def offer(i, yaw, extension=0., lift=0.):
        clock.advance_ms(20)
        s.offer(PositionIntent('xr-finite-test', 1, i, clock.now_ns(),
                'release' if yaw is None else 'held', (0.,)*3,
                sweep=None if yaw is None else (yaw, extension, lift)))
    return s, s.workspaces['side'], sample, clock, offer


@pytest.mark.parametrize('sign', [-1, 1])
def test_mixed_axis_handoff_does_not_retarget_behind_accepted_sweep(sign):
    s,w,sample,c,offer = session()
    p=sample.actual_tcp.p
    r=math.hypot(*p[:2])
    def point(mm, z=0.):
        return w.advance(p,(0.,)*3,(sign*mm*.001/r,0.,z))
    for i in range(21):
        offer(i,sign*.012*i)
    s.sweep_aim(w,sample,p,p)
    prior=point(108)
    for i in range(21,27):
        offer(i,sign*.012*i,0.,.0008*(i-20))
    aim=s.sweep_aim(w,sample,point(190,.0048),prior)
    assert s.tracking_lead(w,aim,p)<=.060
    changed=lambda target: s._sweep_target_changed(target,prior,point(190,.0048),
                                                    point(165),allow_fine=True)
    assert not changed(point(59,.002))
    assert changed(point(120,.002))
    # Once the old target is behind us there is no forward debt to protect.
    assert s._sweep_target_changed(point(59,.002),point(-5),point(190,.0048),
                                   point(165),allow_fine=True)
    offer(27,None)
    assert s.next_command(w,aim,None,sample) is None


@pytest.mark.parametrize('sign', [-1,1])
def test_small_correction_does_not_snap_lagging_endpoint_through_arm(sign):
    s,w,sample,c,offer=session()
    p=sample.actual_tcp.p
    r=math.hypot(*p[:2])
    for i in range(21):
        offer(i,sign*.014*i)
    prev=w.advance(p,(0.,)*3,(sign*.05,0.,0.))
    s.sweep_aim(w,sample,p,prev)
    # 11 mm over 220 ms during a long chase. Keep the near brake point
    # on the measured side of the arm instead of crossing it in one frame.
    for i in range(21,32):
        offer(i,sign*(.28-.001*(i-20)/r))
    aim=s.sweep_aim(w,sample,p,prev)
    assert 0 <= sign*(w.heading(aim)-w.heading(p))*r <= .018001
    # As in motion 357, the measured wrist keeps moving past the first
    # brake heading. Small continued corrections must not drag it back.
    moved=w.advance(p,(0.,)*3,(sign*.015/r,0.,0.))
    sample.actual_tcp=sample.actual_tcp.model_copy(update={'p':moved})
    for i in range(32,37):
        offer(i,sign*(.28-(.011+.001*(i-31))/r))
    aim=s.sweep_aim(w,sample,p,prev)
    assert abs(w.heading(aim)-w.heading(moved))<1e-8
    # An unmistakable turn remains effective on the very next slot.
    for i in range(37,42):
        offer(i,sign*(.28-(.016+.008*(i-36))/r))
    aim=s.sweep_aim(w,sample,p,prev)
    assert sign*(w.heading(aim)-w.heading(p)) < 0
    assert s._sweep_target_changed(aim,prev,aim,prev,allow_fine=True)


def test_small_height_update_and_inward_retreat_are_not_lost():
    s,w,sample,c,offer=session()
    p=sample.actual_tcp.p
    for i in range(21):
        offer(i,.012*i,0.,i*.001)
    prev=w.advance(p,(0.,)*3,(.065,0.,0.))
    aim=s.sweep_aim(w,sample,p,prev)
    pt=w.advance(p,(0.,)*3,(.064,-.01,.012))
    assert s._sweep_target_changed(pt,prev,aim,prev,allow_fine=True)


def test_valid_first_fast_sweep_is_not_blocked_by_earlier_lift():
    s,w,sample,c,offer=session()
    p=sample.actual_tcp.p
    for i in range(21):
        offer(i,.012*i,0.,i*.00085)
    s.sweep_aim(w,sample,p,p)
    for i in range(21,27):
        offer(i,.012*i,0.,.017+(i-20)*.0006)
    aim=s.sweep_aim(w,sample,p,p)
    assert s.tracking_lead(w,aim,p)==.200


def test_identity_scan_is_concurrent_and_rechecks_every_path(tmp_path):
    from candidates.field_identity import scan_metadata
    from scripts.real_robot_finite_position import metadata
    paths=[tmp_path/str(i) for i in range(17)]
    for p in paths:
        p.write_bytes(b'1')
    before=metadata(paths)
    started=Event()
    def scan(batch):
        if batch[0]==paths[0]:
            assert started.wait(2)
        else:
            started.set()
        return metadata(batch)
    with ThreadPoolExecutor(4) as pool:
        assert scan_metadata(paths,scan,pool)==before
        paths[9].write_bytes(b'22')
        assert scan_metadata(paths,metadata,pool)!=before
        paths[-1].unlink()
        with pytest.raises(FileNotFoundError):
            scan_metadata(paths,metadata,pool)


def test_finished_target_with_position_error_cannot_block_new_mixed_input():
    s,w,sample,c,offer=session()
    p=sample.actual_tcp.p
    for i in range(21):
        offer(i,.012*i,0.,i*.001)
    prev=w.advance(p,(0.,)*3,(.03,0.,0.))
    sample.motion_state='FINISHED'
    sample.running_motion=None
    aim=s.sweep_aim(w,sample,p,prev)
    pt=w.advance(p,(0.,)*3,(.02,0.,.008))
    assert s._sweep_target_changed(pt,prev,aim,prev,allow_fine=True)


def test_short_gap_after_a_write_blocks_all_dispatch_until_verified_regrip():
    s,w,sample,c,offer=session()
    offer(0,0.)
    offer(1,.02)
    s.adapter.position_busy=True
    c.advance_ms(103)
    with pytest.raises(ValueError,match='position_input_expired'):
        s.check()
    with pytest.raises(ValueError,match='position_input_expired'):
        offer(2,.03)
    assert s.short_input_gap and not s.tracking


def test_fresh_heartbeat_alone_cannot_reactivate_expired_grip():
    s,w,sample,c,offer=session()
    offer(0,0.)
    c.advance_ms(115)
    s.check()
    assert s.phase=='hold' and s.gate.latest is None
    with pytest.raises(ValueError,match='requires_release'):
        offer(1,.04)
    offer(2,None)
    offer(3,0.)
    assert s.phase=='ready'


def test_same_slot_reuses_both_endpoints_without_duplicate_model_calls(monkeypatch):
    s,w,sample,c,offer=session()
    for i in range(29):
        offer(i,.016*i)
    sample.captured_ns=c.now_ns()
    sample.actual_qd=(1.1,0,0,0,0,0)
    p=sample.actual_tcp.p
    aim=s.sweep_aim(w,sample,p,p)
    calls=[]
    model=s.adapter.position_model
    original=model.forward
    def count(q):
        calls.append(tuple(q))
        return original(q)
    monkeypatch.setattr(model,'forward',count)
    cmd=s.next_command(w,aim,None,sample)
    assert cmd and math.dist(p,cmd[0].p)>.060
    assert calls.count(sample.actual_q)==calls.count(cmd[1])==1


@pytest.mark.asyncio
async def test_queued_release_runs_before_planning(monkeypatch):
    import asyncio
    from app.control.real_arm_sweep import RealTowardJSweepSession
    s,w,sample,c,offer=session()
    offer(0,0.)
    s.tracking=True
    async def snapshot(self,*,following=False):
        asyncio.get_running_loop().call_soon(offer,1,None)
        return sample
    monkeypatch.setattr(RealTowardJSweepSession,'snapshot',snapshot)
    assert await s.snapshot(following=True) is sample
    assert not s.tracking and s.gate.released
