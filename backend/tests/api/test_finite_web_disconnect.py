"""WebSocket close and stop ownership with an injected controller client."""
import asyncio
from types import SimpleNamespace
import pytest
from app.api.teleop_ws import teleop_websocket
from app.control.robot_control import RobotControl,LatestVRFrame
from app.recording.noop import NoopRecorder
from app.diagnostics.store import DiagnosticsStore
from tests.robots.test_finite_position_web import make
from tests.api.test_background_teleop import MemoryWire


async def test_real_towardj_unknown_keeps_fault_visible_without_another_state_read(monkeypatch):
    from app.robots.base import BackendCommandError

    adapter, client, clock = await make(allow_vr=True, arm_sweep=True, continuous_sweep=True)
    client._position_towardj_available = lambda: True
    await adapter.connect()
    control = RobotControl(backend=adapter, latest=LatestVRFrame(), clock=clock, recorder=NoopRecorder())
    await control.connect()
    state = SimpleNamespace(control=control, latest=control.latest, teleop_sender_tasks=set(),
        teleop_owner=None, teleop_owner_lock=asyncio.Lock(), real_control_session_ended=asyncio.Event())
    wire = MemoryWire(state)
    wire.headers = {'host':'test.local', 'origin':'https://test.local'}
    wire.query_params = {'control':'operator'}
    blocked_methods = ('get_robot_state','get_estop_reason','get_kin_data','get_tcp','get_claw','get_running_motion')
    reads_entered = []
    never_returns = asyncio.Event()

    def stalled(method):
        async def read(*args):
            reads_entered.append(method)
            await never_returns.wait()
        return read

    task = asyncio.create_task(teleop_websocket(wire))
    wire.send(dict(v=1,type='hello',request_id='hello'))
    try:
        await wire.wait(lambda row: row['type']=='robot_state')
        adapter._motion_calls.unknown_methods.add('towardj')
        await control._enter_fault('stop_unverified')
        assert client.write_calls==[('stop_move',)]
        assert control._stop_unverified and adapter._latched_fault=='stop_unverified'
        observed_before_stall = len(wire.messages)
        with monkeypatch.context() as faults:
            for method in blocked_methods:
                faults.setattr(client, method, stalled(method))
            # Allow the same 300 ms state-read deadline from the field log to elapse.
            await asyncio.sleep(.36)
            assert not task.done(), (reads_entered, adapter._snapshot_calls.unknown_methods)
            assert not reads_entered and not adapter._snapshot_calls.unknown_methods
            _, message = await wire.wait(lambda row: row['type']=='robot_state'
                and row['robot_state']=='FAULT' and row['fault']=='stop_unverified', after=observed_before_stall)
            assert not message['manual_input_ready']
            assert message['robot_sample_mono_ns']==adapter._snapshot.captured_ns
            assert control._pending_stop_completion
            assert state.teleop_owner is not None and not state.real_control_session_ended.is_set()
        wire.disconnect()
        with pytest.raises(BackendCommandError, match='stop_unverified'):
            await asyncio.wait_for(task, 2)
        assert state.teleop_owner is None and state.real_control_session_ended.is_set()
        assert adapter._motion_calls.unknown_methods=={'towardj'}
        assert client.write_calls==[('stop_move',)]
    finally:
        never_returns.set()
        if not task.done():
            task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        await asyncio.gather(control.stop(), return_exceptions=True)
        await asyncio.gather(adapter.disconnect(), return_exceptions=True)


@pytest.mark.parametrize('allow_reply',[True,False])
async def test_real_sweep_close_drains_entered_stop_completion_read(allow_reply):
    from app.robots.base import BackendCommandError, StopReason
    from app.schemas.messages import TeleopMode

    adapter,client,clock=await make(allow_vr=True,arm_sweep=True,continuous_sweep=True)
    client._position_towardj_available=lambda:True
    control=RobotControl(backend=adapter,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    state=SimpleNamespace(control=control,latest=control.latest,teleop_sender_tasks=set(),
        teleop_owner=None,teleop_owner_lock=asyncio.Lock(),real_control_session_ended=asyncio.Event())
    wire=MemoryWire(state)
    wire.headers={'host':'test.local','origin':'https://test.local'}
    wire.query_params={'control':'operator'}
    entered,release,cancelled=asyncio.Event(),asyncio.Event(),asyncio.Event()
    original=client.get_motion_state

    async def delayed_retained_state(motion_id):
        if not entered.is_set():
            entered.set()
            try:
                await release.wait()
            except asyncio.CancelledError:
                cancelled.set()
                raise
        return await original(motion_id)

    await adapter.connect()
    await control.connect()
    from tests.robots.fake_lebai import FakeLebaiClient

    async def stop_with_retained_task():
        await FakeLebaiClient.stop_move(client)
        client.running_motion=71
        client.motion_state='FINISHED'

    client.stop_move=stop_with_retained_task
    await adapter.stop(StopReason.STALE)
    assert adapter._stop_transaction.confirmed
    client.running_motion=71
    client.motion_state='FINISHED'
    client.get_motion_state=delayed_retained_state
    control.machine.stale()
    control._pending_stop_completion=True
    task=asyncio.create_task(teleop_websocket(wire))
    wire.send(dict(v=1,type='hello',request_id='hello'))
    try:
        await asyncio.wait_for(entered.wait(),1)
        assert adapter._snapshot.read_purpose=='stop_verification'
        assert control.mode is TeleopMode.STALE
        wire.disconnect()
        await asyncio.sleep(.02)
        assert not cancelled.is_set() and not task.done()
        assert state.teleop_owner is not None and not state.real_control_session_ended.is_set()
        if allow_reply:
            release.set()
            await asyncio.wait_for(task,2)
            assert not adapter._snapshot_calls.unknown_methods and not control._stop_unverified
            assert not cancelled.is_set()
        else:
            with pytest.raises(BackendCommandError,match='snapshot_rpc_result_unknown'):
                await asyncio.wait_for(task,2)
            assert adapter._snapshot_calls.unknown_methods=={'get_motion_state'}
            assert control._stop_unverified
        assert state.teleop_owner is None and state.real_control_session_ended.is_set()
        assert client.write_calls==[('stop_move',)]
    finally:
        release.set()
        if not task.done():task.cancel()
        await asyncio.gather(task,return_exceptions=True)
        await asyncio.gather(control.stop(),return_exceptions=True)
        await adapter.disconnect()


async def test_idle_page_close_finishes_started_read_without_poisoning_connection():
    a,c,clock=await make();await a.connect()
    control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    await control.connect()
    state=SimpleNamespace(control=control,latest=control.latest,teleop_sender_tasks=set(),
        teleop_owner=None,teleop_owner_lock=asyncio.Lock())
    wire=MemoryWire(state);entered=asyncio.Event();release=asyncio.Event();cancelled=[]
    original=c.get_estop_reason
    async def blocked():
        entered.set()
        try:await release.wait()
        except asyncio.CancelledError:cancelled.append(True);raise
        return await original()
    c.get_estop_reason=blocked
    task=asyncio.create_task(teleop_websocket(wire))
    wire.send(dict(v=1,type='hello',request_id='hello'))
    try:
        await asyncio.wait_for(entered.wait(),1)
        wire.disconnect()
        await asyncio.sleep(.02)
        assert not cancelled and not task.done()
        intruder=MemoryWire(state)
        await teleop_websocket(intruder)
        assert intruder.messages[0]['reason']=='controller_occupied'
        release.set()
        await asyncio.wait_for(task,2)
        assert not a._snapshot_calls.unknown_methods and not control._stop_unverified
        assert [r[0] for r in c.write_calls]==['stop_move']
        assert state.teleop_owner is None
    finally:
        release.set()
        if not task.done():task.cancel()
        await asyncio.gather(task,return_exceptions=True)
        await asyncio.gather(control.stop(),return_exceptions=True)
        await a.disconnect()


async def test_idle_proof_never_applies_after_any_motion_or_claw_entry():
    a,c,clock=await make()
    try:
        await a.connect()
        assert a.web_idle_close_safe()
        a._client.move_entries=1
        assert not a.web_idle_close_safe()
        a._client.move_entries=0;a._client.claw_entries=1
        assert not a.web_idle_close_safe()
        a._client.claw_entries=0;a._snapshot_calls.unknown_methods.add('get_tcp')
        assert not a.web_idle_close_safe()
    finally:await a.disconnect()


@pytest.mark.parametrize('after_motion',[False,True])
async def test_disconnect_during_owned_stop_verification_does_not_cancel_stop(monkeypatch,after_motion):
    from app.api import teleop_ws
    from fastapi import WebSocketDisconnect
    from unittest.mock import AsyncMock
    from app.robots.base import StopReason
    a,c,clock=await make(allow_vr=after_motion,arm_sweep=after_motion,continuous_sweep=after_motion)
    if after_motion:c._position_towardj_available=lambda:True
    await a.connect()
    control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    await control.connect()
    if after_motion:
        # Match the real exit with a returned stop from an earlier arm move
        # and a second verification already owned by the receiver.
        a._client.move_entries=1
        await a.stop(StopReason.GRIP_RELEASED)
        assert a._stop_transaction.confirmed and not a.web_idle_close_safe()
    state=SimpleNamespace(control=control,latest=control.latest,teleop_sender_tasks=set(),
        teleop_owner=None,teleop_owner_lock=asyncio.Lock(),diagnostics=DiagnosticsStore(),runtime_backend='LEBAI')
    wire=MemoryWire(state);entered=asyncio.Event();release=asyncio.Event();cancelled=[]
    if after_motion:
        wire.headers={'host':'test.local','origin':'https://test.local'}
        wire.query_params={'control':'operator'}
    control.arm=AsyncMock();control.prepare=AsyncMock()
    original=c.get_estop_reason
    async def blocked():
        if a._stop_lock.locked() and not release.is_set():
            entered.set()
            try:await release.wait()
            except asyncio.CancelledError:cancelled.append(True);raise
        return await original()
    c.get_estop_reason=blocked
    async def diagnostics(*args,**kwargs):
        await entered.wait()
        raise WebSocketDisconnect()
    monkeypatch.setattr(teleop_ws,'_delayed_diagnostics_sender',diagnostics)
    task=asyncio.create_task(teleop_websocket(wire))
    wire.send(dict(v=1,type='hello',request_id='hello'))
    wire.send(dict(v=1,type='disarm',request_id='idle-stop'))
    try:
        await asyncio.wait_for(entered.wait(),1)
        await asyncio.sleep(.02)
        assert not cancelled and not task.done()
        wire.send(dict(v=1,type='arm_request',request_id='buffered-arm'))
        wire.send(dict(v=1,type='prepare_request',request_id='buffered-prepare'))
        release.set();await asyncio.wait_for(task,2)
        control.arm.assert_not_awaited();control.prepare.assert_not_awaited()
        assert not control._stop_unverified and not a._snapshot_calls.unknown_methods
        assert [r[0] for r in c.write_calls]==['stop_move']
    finally:
        release.set()
        if not task.done():task.cancel()
        await asyncio.gather(task,return_exceptions=True)
        await asyncio.gather(control.stop(),return_exceptions=True);await a.disconnect()


async def test_real_read_timeout_still_latches_unknown_in_idle_drain():
    a,c,clock=await make();await a.connect()
    control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    await control.connect()
    state=SimpleNamespace(control=control,latest=control.latest,teleop_sender_tasks=set(),
        teleop_owner=None,teleop_owner_lock=asyncio.Lock())
    wire=MemoryWire(state);entered=asyncio.Event();release=asyncio.Event()
    async def blocked():entered.set();await release.wait();return 0
    c.get_estop_reason=blocked
    task=asyncio.create_task(teleop_websocket(wire));wire.send(dict(v=1,type='hello',request_id='hello'))
    try:
        await asyncio.wait_for(entered.wait(),1);wire.disconnect()
        await asyncio.wait_for(asyncio.gather(task,return_exceptions=True),2)
        assert 'get_estop_reason' in a._snapshot_calls.unknown_methods
        assert control._stop_unverified
        assert not a.web_idle_close_safe()
    finally:
        release.set()
        if not task.done():task.cancel()
        await asyncio.gather(task,return_exceptions=True)
        await asyncio.gather(control.stop(),return_exceptions=True);await a.disconnect()


async def test_real_page_timeout_reports_read_fault_before_retiring_the_session():
    from app.robots.base import BackendCommandError, StopReason
    from tests.robots.fake_lebai import FakeLebaiClient

    adapter, client, clock = await make(allow_vr=True, arm_sweep=True, continuous_sweep=True)
    client._position_towardj_available = lambda: True
    diagnostics = []
    async def record(event, _clock_ns):
        diagnostics.append(event)
    adapter._event_callback = record
    await adapter.connect()
    control = RobotControl(backend=adapter, latest=LatestVRFrame(), clock=clock, recorder=NoopRecorder())
    await control.connect()

    async def stop_with_retained_task():
        await FakeLebaiClient.stop_move(client)
        client.running_motion = 71
        client.motion_state = 'FINISHED'

    client.stop_move = stop_with_retained_task
    await adapter.stop(StopReason.STALE)
    assert adapter._stop_transaction.confirmed

    app = SimpleNamespace(control=control, latest=control.latest, teleop_sender_tasks=set(),
        teleop_owner=None, teleop_owner_lock=asyncio.Lock(), real_control_session_ended=asyncio.Event())
    wire = MemoryWire(app)
    wire.headers = {'host':'test.local', 'origin':'https://test.local'}
    wire.query_params = {'control':'operator'}
    release = asyncio.Event()
    async def stalled():
        await release.wait()
        return 71
    client.get_running_motion = stalled
    task = asyncio.create_task(teleop_websocket(wire))
    wire.send(dict(v=1,type='hello',request_id='hello'))
    try:
        with pytest.raises(BackendCommandError):
            await asyncio.wait_for(task, 2)
        notices = [m for m in wire.messages if m['type']=='connection_rejected']
        assert len(notices)==1 and notices[0]['reason']=='backend_fault'
        assert '状态读取超时' in notices[0]['message'] and '停止状态未确认' in notices[0]['message']
        assert any(e['kind']=='snapshot_read_failed' and e['read_purpose']=='state'
                   and e['unknown_methods']==['get_running_motion'] for e in diagnostics)
        assert app.real_control_session_ended.is_set() and app.teleop_owner is None
        assert adapter._snapshot_calls.unknown_methods=={'get_running_motion'}
        assert control._stop_unverified and adapter._latched_fault=='stop_unverified'
        assert client.write_calls==[('stop_move',)]
    finally:
        release.set()
        if not task.done():task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        await asyncio.gather(control.stop(), return_exceptions=True)
        await adapter.disconnect()


async def test_external_cancel_during_idle_drain_joins_children(monkeypatch):
    from app.api import teleop_ws
    a,c,clock=await make();await a.connect()
    control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    await control.connect()
    state=SimpleNamespace(control=control,latest=control.latest)
    wire=MemoryWire(state);entered=asyncio.Event();release=asyncio.Event();draining=asyncio.Event()
    children=[];registered=set()
    async def blocked():entered.set();await release.wait();return 0
    c.get_estop_reason=blocked
    original=teleop_ws._drain_idle_web_close
    async def drain(control,tasks,*args):
        children.extend(tasks);draining.set()
        await original(control,tasks,*args)
    monkeypatch.setattr(teleop_ws,'_drain_idle_web_close',drain)
    task=asyncio.create_task(teleop_ws._run_coupled_session(wire,control,registered))
    wire.send(dict(v=1,type='hello',request_id='hello'))
    try:
        await asyncio.wait_for(entered.wait(),1);wire.disconnect()
        await asyncio.wait_for(draining.wait(),1);await asyncio.sleep(0)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):await task
        assert children and all(child.done() for child in children)
        assert not registered
    finally:
        release.set()
        for child in children:
            if not child.done():child.cancel()
        await asyncio.gather(*children,return_exceptions=True)
        await asyncio.gather(control.stop(),return_exceptions=True);await a.disconnect()
