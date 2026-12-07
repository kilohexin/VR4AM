"""Real selector exercised only with explicitly injected in-memory clients."""
from dataclasses import replace
import math
import pytest
from app.control.finite_position_types import PositionIntent
from app.robots.base import BackendCommandError
from tests.robots.finite_position_fixture import fixture


def profile():
    s,c,clock=fixture()
    s=replace(s,ip='192.168.42.10',control=replace(s.control,
        max_joint_speed_radps=.05,max_joint_acceleration_radps2=.2))
    return s,c,clock


async def make(authorize=lambda:None,**profile_options):
    from app.robots.finite_position_web import RealFinitePositionAdapter
    s,c,clock=profile()
    async def factory(ip):
        assert ip==s.ip
        return c
    a=RealFinitePositionAdapter(s,client_factory=factory,position_model=c.model,
        authorize=authorize,clock=clock.now_ns,sleep=clock.sleep,**profile_options)
    return a,c,clock


@pytest.mark.parametrize('outside_workspace',[False,True])
async def test_no_return_continuous_connection_stays_locked_until_a_checks_ready_pose(outside_workspace):
    from app.control.robot_control import LatestVRFrame,RobotControl
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode,VRFrame

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    if outside_workspace:
        client.kin_data['actual_tcp_pose']['x']=adapter.settings.startup_tcp_max_m[0]+.006
    control=RobotControl(backend=adapter,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder(),
        prepare_on_arm=True,explicit_preparation=True)
    try:
        await adapter.connect()
        await control.connect()
        assert control.mode is TeleopMode.READY
        control.latest.publish(VRFrame(v=1,type='vr_frame',session_id='quest-test',seq=1,client_mono_ms=1,
            tracking_valid=True,visibility='visible',
            right=dict(p=[0,0,0],q=[0,0,0,1],grip=False,trigger=0)),clock.now_ns())
        await control.tick()
        await control.arm()
        assert control._preparation_unlocked() and control.finite_position_session is None
        reason=('arm_blocked_by_preflight:tcp_outside_startup_envelope' if outside_workspace
                else 'arm_prepare_failed:saved_ready_pose_mismatch')
        with pytest.raises(RuntimeError,match=reason):
            await control.prepare()
        assert control.mode is not TeleopMode.ARMED and control.finite_position_session is None
        assert not client.write_calls
    finally:
        await adapter.disconnect()


async def test_real_sweep_display_does_not_requery_a_known_finished_task():
    from app.robots.base import StopReason
    from tests.robots.fake_lebai import FakeLebaiClient

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    client.running_motion=71
    client.motion_state='FINISHED'
    original=client.get_motion_state

    async def slow_repeat(motion_id):
        clock.advance_ms(205)
        return await original(motion_id)

    async def stop_with_retained_id():
        await FakeLebaiClient.stop_move(client)

    client.stop_move=stop_with_retained_id
    try:
        await adapter.connect()
        assert client.read_calls.count('get_motion_state')==1
        client.get_motion_state=slow_repeat
        clock.advance_ms(20)
        await adapter.get_state()
        assert adapter._snapshot.captured_ns==clock.now_ns()
        assert adapter._snapshot.motion_state=='FINISHED'
        assert client.read_calls.count('get_motion_state')==1
        assert not adapter._snapshot_calls.unknown_methods
        client.get_motion_state=original
        client.running_motion=72
        await adapter.get_state()
        assert client.read_calls.count('get_motion_state')==2
        adapter._begin_motion_epoch()
        await adapter.get_state()
        assert client.read_calls.count('get_motion_state')==3
        await adapter.stop(StopReason.DISCONNECT)
        assert client.read_calls.count('get_motion_state')>3
        assert adapter._stop_transaction.confirmed
        assert client.write_calls==[('stop_move',)]
    finally:
        await adapter.disconnect()


async def test_real_sweep_display_does_not_replace_motion_feedback_in_following_window():
    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    try:
        await adapter.connect()
        binding=adapter.bind_position_generation(1)
        sample=await adapter._read_snapshot(read_purpose='position_progress')
        adapter._publish_sweep_display(binding,sample)
        adapter.position_busy=True
        reads=len(client.read_calls)
        clock.advance_ms(125.)
        shown=await adapter.get_state()
        assert shown.robot_sample_mono_ns==sample.captured_ns
        assert adapter._snapshot is sample and len(client.read_calls)==reads

        clock.advance_ms(175.)
        shown=await adapter.get_state()
        assert shown.robot_sample_mono_ns==clock.now_ns() and len(client.read_calls)>reads
        assert adapter._snapshot is sample
    finally:
        adapter.position_busy=False
        await adapter.disconnect()


@pytest.mark.parametrize('state_case',['idle','early_idle','moving','paused','foreign_task','foreign_during_recheck','foreign_same_pose'])
async def test_real_sweep_rechecks_a_confirmed_stop_after_idle_feedback_shift(state_case):
    from app.robots.base import StopReason

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    try:
        await adapter.connect()
        await adapter.stop(StopReason.FAULT)
        transaction=adapter._stop_transaction
        assert transaction.confirmed
        if state_case=='early_idle':
            # Match the B-stop trace: the old window has less than 300 ms
            # remaining and the latest IDLE sample just crosses the TCP limit.
            prior_window=transaction.verification_started_ns
            remaining=prior_window+adapter._stop_verification_ns-clock.now_ns()
            assert 0<remaining<300_000_000
            client.kin_data['actual_tcp_pose']['x'] += .000505
        else:
            clock.advance_ms(15000)
        if state_case not in ('foreign_same_pose','early_idle'):
            client.kin_data['actual_joint_pose'][0] += .0017
            client.kin_data['actual_tcp_pose']['x'] += .00114
        if state_case=='moving':
            client.kin_data['actual_joint_speed'][0] = .03
        elif state_case=='paused':
            client.robot_state='PAUSED'
        elif state_case in ('foreign_task','foreign_same_pose'):
            client.running_motion=71
            client.motion_state='FINISHED'
        elif state_case=='foreign_during_recheck':
            async def foreign_after_first_sample(_read_started):
                client.running_motion=71
                client.motion_state='FINISHED'
                await clock.sleep(.02)
            adapter._wait_for_next_stop_sample=foreign_after_first_sample
        reads=len(client.read_calls)
        if state_case in ('idle','early_idle'):
            await adapter.stop(StopReason.GRIP_RELEASED)
            assert transaction.confirmed and adapter._latched_fault is None
            if state_case=='early_idle':
                assert transaction.verification_started_ns>prior_window
                assert clock.now_ns()-transaction.stable_since_ns>=300_000_000
        else:
            with pytest.raises(BackendCommandError,match='stop_incomplete'):
                await adapter.stop(StopReason.GRIP_RELEASED)
            assert not transaction.confirmed and adapter._latched_fault=='stop_incomplete'
        assert transaction is adapter._stop_transaction and len(client.read_calls)>reads
        assert client.write_calls==[('stop_move',)]
    finally:
        await adapter.disconnect()


async def test_real_sweep_already_stopped_idle_gap_only_revokes_local_control():
    from app.control.robot_control import LatestVRFrame, RobotControl
    from app.recording.noop import NoopRecorder
    from app.robots.base import StopReason
    from app.schemas.messages import TeleopMode, VRFrame

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    control=RobotControl(backend=adapter,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    try:
        await adapter.connect();await control.connect()
        await adapter.stop(StopReason.HOME)
        assert adapter._stop_transaction.confirmed
        frame=VRFrame(v=1,type='vr_frame',session_id='quest-test',seq=1,client_mono_ms=1,
                      tracking_valid=True,visibility='visible',right=dict(p=[0,0,0],q=[0,0,0,1],grip=False,trigger=0))
        control.latest.publish(frame,clock.now_ns())
        before=len(client.read_calls)
        clock.advance_ms(350)
        await control.tick()
        assert control.mode is TeleopMode.DISARMED and not control._fault
        assert len(client.read_calls)==before and client.write_calls==[('stop_move',)]
    finally:
        await adapter.disconnect()


async def test_real_sweep_logs_kinematics_window_inside_the_owned_snapshot():
    import asyncio
    from time import perf_counter_ns

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    await adapter.connect()
    kin=client.get_kin_data
    tcp=client.get_tcp
    returned=asyncio.Event()
    native={}

    async def measured_kinematics():
        native["start"]=perf_counter_ns()
        result=await kin()
        native["end"]=perf_counter_ns()
        returned.set()
        return result

    async def later_tcp():
        await returned.wait()
        await asyncio.sleep(.01)
        clock.advance_ms(15)
        return await tcp()

    client.get_kin_data=measured_kinematics
    client.get_tcp=later_tcp
    try:
        captured=clock.now_ns()
        sample=await adapter._read_snapshot(read_purpose="position_progress")
        timing=sample.diagnostic_timing
        assert timing["acquired_ns"] <= timing["kinematics_started_ns"] <= native["start"]
        assert native["end"] <= timing["kinematics_completed_ns"] < timing["completed_ns"]
        assert sample.captured_ns==captured
        assert sample.read_completed_ns-captured==15_000_000
        assert not client.write_calls
    finally:
        await adapter.disconnect()


async def test_real_sweep_does_not_complete_a_stop_started_after_display_sampling(monkeypatch):
    from app.control.robot_control import LatestVRFrame,RobotControl
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    try:
        await adapter.connect()
        control=RobotControl(backend=adapter,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
        control.machine.mode=TeleopMode.HOLD
        binding=adapter.bind_position_generation(1)
        sample=await adapter._read_snapshot(read_purpose='position_progress')
        adapter._publish_sweep_display(binding,sample)

        async def recording_yields_to_stop(_message):
            control.machine.stale()
            control._pending_stop_completion=True
            control._advance_control_generation()

        monkeypatch.setattr(control,'_record_state_message',recording_yields_to_stop)
        await control.state_message()
        assert control._pending_stop_completion and control.machine.mode is TeleopMode.STALE

        async def record_only(_message):
            pass

        monkeypatch.setattr(control,'_record_state_message',record_only)
        reads=len(client.read_calls)
        await control.state_message()
        assert len(client.read_calls)>reads
        assert not control._pending_stop_completion and control.machine.mode is TeleopMode.DISARMED
    finally:
        await adapter.disconnect()


async def test_real_sweep_stop_read_timeout_is_not_hidden_by_terminal_task_cache():
    import asyncio
    from app.robots.base import StopReason
    from tests.robots.fake_lebai import FakeLebaiClient

    adapter,client,_=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    client.running_motion=71
    client.motion_state='FINISHED'
    await adapter.connect()

    async def blocked_task_state(_motion_id):
        await asyncio.Event().wait()

    async def stop_with_retained_id():
        await FakeLebaiClient.stop_move(client)

    client.get_motion_state=blocked_task_state
    client.stop_move=stop_with_retained_id
    try:
        with pytest.raises(BackendCommandError,match='^sdk_timeout:get_motion_state$'):
            await adapter.stop(StopReason.DISCONNECT)
        assert adapter._snapshot_calls.unknown_methods=={'get_motion_state'}
        assert adapter._latched_fault=='stop_unverified'
        with pytest.raises(BackendCommandError,match='^snapshot_rpc_result_unknown$'):
            await adapter.stop(StopReason.SHUTDOWN)
        assert client.write_calls==[('stop_move',)]
    finally:
        await adapter.disconnect()


async def test_real_sweep_stop_samples_fit_original_window_with_parallel_field_reads():
    import asyncio
    from app.robots.base import StopReason

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    await adapter.connect()
    active=0
    maximum=0

    def delayed(read):
        async def query():
            nonlocal active, maximum
            first=active==0
            active+=1
            maximum=max(maximum,active)
            try:
                await asyncio.sleep(0)
                if first:
                    clock.advance_ms(23)
                return await read()
            finally:
                active-=1
        return query

    for name in ('get_robot_state','get_estop_reason','get_kin_data','get_tcp','get_claw','get_running_motion'):
        setattr(client,name,delayed(getattr(client,name)))

    try:
        await adapter.stop(StopReason.DISCONNECT)
        assert maximum==6
        assert adapter._stop_transaction.confirmed
        assert not adapter._latched_fault
        assert client.write_calls==[('stop_move',)]
        assert adapter._stop_verification_ns==500_000_000
        assert adapter._stop_rpc_timeout_s==1
    finally:
        await adapter.disconnect()


@pytest.mark.parametrize('continuous,reply_ms,stationary,expected', [
    (True, 422, True, None),
    (True, 999, True, None),
    (True, 1001, True, 'sdk_timeout:stop_move'),
    (True, 422, False, 'stop_incomplete'),
    (False, 422, True, 'sdk_timeout:stop_move'),
])
async def test_real_web_stop_waits_for_receipt_then_verifies_feedback(continuous,reply_ms,stationary,expected):
    from app.robots.base import StopReason

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=continuous)
    client._position_towardj_available=lambda:True
    events=[]
    original=client.stop_move

    async def delayed_stop():
        await original()
        clock.advance_ms(reply_ms)
        if not stationary:
            client.robot_state='MOVING'

    async def record(row,_stamp):
        events.append(row)

    adapter._event_callback=record
    client.stop_move=delayed_stop
    try:
        await adapter.connect()
        if expected is None:
            await adapter.stop(StopReason.FAULT)
        else:
            with pytest.raises(BackendCommandError,match=f'^{expected}$'):
                await adapter.stop(StopReason.FAULT)
        assert client.write_calls==[('stop_move',)]
        result=next(row for row in events if row['kind']=='stop_diagnostics')
        assert result['rpc_calls'][0]['timeout_ms']==(1000 if continuous else 200)
        if expected and expected.startswith('sdk_timeout'):
            assert result['samples']==[] and adapter._latched_fault=='stop_unverified'
        else:
            assert result['verification_deadline_ns']-result['verification_started_ns']==500_000_000
            assert result['samples']
            if expected is None:
                assert result['samples'][-1]['observed_ns']-result['stable_since_ns']>=300_000_000
                assert result['outcome']=='confirmed' and adapter._latched_fault is None
            else:
                assert result['outcome']=='failed' and adapter._latched_fault=='stop_incomplete'
    finally:
        await adapter.disconnect()


async def test_real_selector_natural_arrival_and_explicit_identity():
    a,c,clock=await make()
    try:
        await a.connect();a.bind_position_generation(1)
        intent=PositionIntent('web',1,1,clock.now_ns(),'held',(1.,0.,0.))
        plan=await a.plan_step(intent,authorize=lambda:None)
        result=await a.execute_step(plan,before_entry=lambda:None,
            monitor_authorize=lambda:None,on_entered=lambda:None)
        assert result.complete,result
        assert [r[0] for r in c.write_calls]==['movej']
        assert a.position_policy=='finite_position_web' and a.position_candidate
        assert a.position_arrival_policy.name=='coarse_grasp'
        assert (await a.get_state()).backend=='LEBAI'
    finally:await a.disconnect()


async def test_expired_scope_denies_connect_and_home_never_moves():
    def denied():raise ValueError('position_web_scope_expired')
    a,c,_=await make(denied)
    with pytest.raises(ValueError,match='scope_expired'):await a.connect()
    assert not c.write_calls
    a,_,_=await make()
    with pytest.raises(BackendCommandError,match='home_disabled'):await a.home(None,None)
    with pytest.raises(BackendCommandError,match='stream_disabled'):await a.submit_tcp(None,1)


async def test_revocation_after_planning_is_zero_native_move():
    allowed=[True]
    def guard():
        if not allowed[0]:raise ValueError('position_web_scope_expired')
    a,c,clock=await make(guard)
    try:
        await a.connect();a.bind_position_generation(1)
        plan=await a.plan_step(PositionIntent('web',1,1,clock.now_ns(),'held',(1,0,0)),authorize=lambda:None)
        allowed[0]=False
        result=await a.execute_step(plan,before_entry=lambda:None,
            monitor_authorize=lambda:None,on_entered=lambda:None)
        assert not result.complete and not result.entered
        assert not c.write_calls
    finally:await a.disconnect()


async def test_actual_native_boundary_rechecks_age_after_scope_check_cost():
    a,c,clock=await make()
    async def guarded(args,check):
        await clock.sleep(.101)
        check()
        return await c.movej(*args)
    c._position_guarded_movej=guarded
    try:
        await a.connect();a.bind_position_generation(1)
        p=await a.plan_step(PositionIntent('web',1,1,clock.now_ns(),'held',(1,0,0)),authorize=lambda:None)
        result=await a.execute_step(p,before_entry=lambda:None,monitor_authorize=lambda:None,on_entered=lambda:None)
        assert not result.entered and result.reason=='position_snapshot_expired'
        assert c.write_calls==[]
    finally:await a.disconnect()


@pytest.mark.parametrize('changed_before_write', [False, True])
async def test_sweep_read_only_planning_does_not_repeat_full_identity_guard(changed_before_write):
    from app.robots.finite_position_web import RealFinitePositionAdapter
    from scripts.run_finite_position_web import WebWindow, WindowClient

    s, c, clock = profile()
    scans = 0
    changed = False
    entry_scans = []
    move = c.movej

    async def checked_move(*args):
        entry_scans.append(scans)
        return await move(*args)

    c.movej = checked_move

    def identity():
        nonlocal scans
        scans += 1
        if changed:
            raise ValueError('position_web_identity_changed')

    window = WebWindow(identity, clock=clock.now_ns, arm_sweep=True)

    async def factory(ip):
        return WindowClient(c, window)

    a = RealFinitePositionAdapter(s, client_factory=factory, position_model=c.model,
        authorize=window.check, allow_vr=True, arm_sweep=True, clock=clock.now_ns, sleep=clock.sleep)
    try:
        await a.connect()
        a.bind_position_generation(1)
        scans = 0
        intent = PositionIntent('xr-finite-test', 1, 1, clock.now_ns(), 'held', (1., 0., 0.))
        plan = await a.plan_step(intent, authorize=lambda:None)
        assert scans == 0
        assert window.native_entries['kinematics_inverse'] == 1
        assert window.native_entries['kinematics_forward'] == 5
        changed = changed_before_write
        result = await a.execute_step(plan, before_entry=lambda:None,
            monitor_authorize=lambda:None, on_entered=lambda:None)
        assert result.complete is not changed_before_write
        assert window.native_entries['movej'] == int(not changed_before_write)
        assert window.native_entries['stop_move'] == 0
        assert entry_scans == ([] if changed_before_write else [1])
        if changed_before_write:
            assert scans == 1
        else:
            assert scans > 1
    finally:
        await a.disconnect()


async def test_claw_final_boundary_keeps_one_hundred_ms_feedback_limit():
    a,c,clock=await make()
    async def guarded(args,check):
        await clock.sleep(.101);check()
        return await c.set_claw(*args)
    c._position_guarded_claw=guarded
    try:
        await a.connect()
        with pytest.raises(BackendCommandError):await a.set_gripper(.2)
        assert not any(r[0]=='set_claw' for r in c.write_calls)
    finally:await a.disconnect()


async def test_prepare_final_boundary_rechecks_authority_after_identity_cost():
    from app.robots.base import HomeOptions
    a,c,clock=await make()
    allowed=[True]
    def authorize():
        if not allowed[0]:raise RuntimeError('revoked')
    async def guarded(args,check):
        allowed[0]=False;check()
        return await c.movej(*args)
    c._position_guarded_movej=guarded
    try:
        await a.connect()
        with pytest.raises(BackendCommandError):
            await a.prepare(HomeOptions(.05,60.,math.radians(.1),.02,.3),lambda phase:None,authorize=authorize)
        assert not any(r[0]=='movej' for r in c.write_calls)
    finally:await a.disconnect()


def test_explicit_selection_preserves_fake_and_default_backend():
    from app.main import build_backend
    from app.recording.noop import NoopRecorder
    from app.config import Settings
    from app.robots.finite_position_web import RealFinitePositionAdapter
    s,c,_=profile();settings=replace(Settings.load(),backend='lebai',lebai=s)
    async def factory(ip):return c
    default=build_backend(settings,NoopRecorder(),factory)
    assert type(default).__name__=='RealLebaiAdapter'
    web=build_backend(settings,NoopRecorder(),factory,real_finite_position=True,
        real_position_authorize=lambda:None,real_position_model=c.model)
    assert isinstance(web,RealFinitePositionAdapter)
    with pytest.raises(ValueError):build_backend(settings,NoopRecorder(),factory,real_finite_position=True)


async def test_controller_status_marks_real_web_policy():
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    a,c,clock=await make()
    control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    assert control._position_status_message().policy=='finite_position_web'


async def test_ordinary_state_read_can_cross_normal_prepare_stop_generation():
    a,c,clock=await make()
    try:
        await a.connect();original=c.get_kin_data
        async def changed():
            a._pump.invalidate()
            return await original()
        c.get_kin_data=changed
        state=await a.get_state()
        assert state.backend=='LEBAI' and not a._snapshot_calls.unknown_methods
    finally:await a.disconnect()


def test_production_diagnostics_wrapper_preserves_recording_health(tmp_path):
    from app.diagnostics.recorder import DiagnosticsRecorder
    from app.diagnostics.store import DiagnosticsStore
    from app.recording.commissioning import CommissioningRecorder
    primary=CommissioningRecorder(tmp_path,metadata={})
    recorder=DiagnosticsRecorder(primary,DiagnosticsStore())
    primary.dropped_normal_events=1
    assert recorder.dropped_normal_events==1
    primary.fatal_error='disk_failed'
    assert recorder.fatal_error=='disk_failed'


async def test_wrapped_recording_drop_prevents_next_step(tmp_path):
    from app.diagnostics.recorder import DiagnosticsRecorder
    from app.diagnostics.store import DiagnosticsStore
    from app.recording.commissioning import CommissioningRecorder
    from app.control.finite_position_session import FinitePositionSession
    from tests.robots.test_finite_position_adapter import prepared
    a,c,clock,_=await prepared()
    primary=CommissioningRecorder(tmp_path,metadata={});primary.dropped_normal_events=1
    recorder=DiagnosticsRecorder(primary,DiagnosticsStore())
    session=FinitePositionSession(a,a.position_binding,clock=clock.now_ns,recorder=recorder,authorize=lambda:None)
    try:
        session.offer(PositionIntent('web',1,1,clock.now_ns(),'held',(1,0,0)))
        await session.advance()
        assert session.phase=='fault' and session.reason=='position_recording_unavailable'
        assert c.write_calls==[]
    finally:await a.disconnect()


@pytest.mark.parametrize('planning_delay_s',[0.,.12])
async def test_app_unlock_prepare_translation_release_and_progressive_claw(monkeypatch,planning_delay_s):
    """Production app/controller and real selector, with no native SDK loaded."""
    import asyncio,time
    from unittest.mock import AsyncMock
    from app.main import create_app
    import app.main as main_module
    from app.config import Settings,DEFAULT_CONFIG
    from app.control.robot_control import RobotControl
    from app.schemas.messages import VRFrame
    from app.api.teleop_ws import _parse_message
    from app.recording.noop import NoopRecorder
    from tests.robots.finite_position_fixture import PositionClient
    class Clock:
        def now_ns(self):return time.monotonic_ns()
    c=PositionClient(Clock());s,_,_=profile()
    s=replace(s,teleop_ready_q=tuple(c.kin_data['actual_joint_pose']))
    settings=replace(Settings.load(DEFAULT_CONFIG),backend='lebai',lebai=s)
    monkeypatch.setattr(main_module,'build_recorder',lambda *a,**kw:NoopRecorder())
    monkeypatch.setattr(RobotControl,'start',AsyncMock())
    async def factory(ip):assert ip==s.ip;return c
    app=create_app(settings=settings,client_factory=factory,real_finite_position=True,
        real_position_authorize=lambda:None,real_position_model=c.model)
    async with app.router.lifespan_context(app):
        control=app.state.control;seq=0;intent_seq=0;held=False
        def position(event):
            nonlocal intent_seq
            intent_seq+=1
            control.accept_position_input(_parse_message(dict(v=1,type='finite_position_input',
                session_id='web',generation=gen,seq=intent_seq,kind=event,
                vector=[1,0,0] if event=='held' else [0,0,0])),control.clock.now_ns())
        original_plan=app.state.backend.plan_step
        async def delayed_plan(*args,**kwargs):
            await asyncio.sleep(planning_delay_s)
            return await original_plan(*args,**kwargs)
        app.state.backend.plan_step=delayed_plan
        def heartbeat():
            nonlocal seq
            seq+=1
            frame=VRFrame(v=1,type='vr_frame',session_id='desktop',seq=seq,client_mono_ms=seq,
                tracking_valid=True,visibility='visible',right=dict(p=[0,0,0],q=[0,0,0,1],grip=False,trigger=0))
            control.latest.publish(frame,control.clock.now_ns())
            if held:position('held')  # finite intent has its own lease, separate from neutral VR health frames
        async def keep_fresh():
            while True:heartbeat();await asyncio.sleep(.02)
        heartbeat();refresh=asyncio.create_task(keep_fresh())
        try:
            await control.tick()
            await control.arm()
            assert c.write_calls==[] and control._preparation_unlocked()
            await control.prepare()
            assert [r[0] for r in c.write_calls]==['stop_move','movej']
            status=await control.state_message()
            assert status.manual_input_ready and status.finite_position.policy=='finite_position_web'
            gen=control.control_generation
            held=True;position('held')
            released=False
            for _ in range(200):
                assert control._fault is None,control._fault
                if sum(r[0]=='movej' for r in c.write_calls)==2 and not released:
                    held=False;position('release');released=True
                await control.tick();await asyncio.sleep(.03)
                if released and not control.finite_position_session.busy:break
            assert released and not control._fault
            if planning_delay_s:assert intent_seq>2, 'the slow plan must receive new held samples before release'
            assert not control.finite_position_session.busy,str((control.finite_position_session.view(),
                [(f.f_code.co_name,f.f_lineno) for f in control.finite_position_session.worker.get_stack()],
                c.robot_state,c.motion_state,c.kin_data['actual_joint_pose'],
                (time.monotonic_ns()-c.start_ns)/1e9,app.state.backend._snapshot.actual_tcp.p))
            assert [r[0] for r in c.write_calls]==['stop_move','movej','movej']
            await control.command_gripper(.2);await control.command_gripper(.35)
            assert [r[0] for r in c.write_calls][-2:]==['set_claw','set_claw']
            assert c.write_calls[-2][2]!=c.write_calls[-1][2]
        finally:
            held=False;refresh.cancel();await asyncio.gather(refresh,return_exceptions=True)
