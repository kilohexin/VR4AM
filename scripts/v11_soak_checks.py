"""Injected V1.1 WebSocket soak. Run via offline_tests.py --v11-package DIR
scripts/v11_soak_checks.py -s. V11_SOAK_CYCLES sets owner lifetimes, each
with 500 neutral frames at simulated 50 Hz. This is accelerated, not real time.
"""
import asyncio
from collections import Counter
import gc
import json
import os
import threading
import time
from types import SimpleNamespace

import pytest
from starlette.websockets import WebSocket

from scripts.v11_idle_checks import frame, rig
from app.api.teleop_ws import teleop_websocket
from app.recording.commissioning import CommissioningRecorder
from app.v11.field_rejoin import OperatorRun, settled


def resources():
    """Measure this pytest worker only, after warming up the recorder."""
    gc.collect()
    pool = asyncio.get_running_loop()._default_executor
    sample = dict(threads=threading.active_count(), tasks=len(asyncio.all_tasks()),
                  pool_workers=len(pool._threads), pool_limit=pool._max_workers)
    if os.name == 'nt':
        import ctypes as ct
        from ctypes.wintypes import DWORD, HANDLE

        class Memory(ct.Structure):
            _fields_ = [('size', DWORD), ('faults', DWORD), ('peak', ct.c_size_t),
                        ('rss', ct.c_size_t), ('remaining', ct.c_size_t * 6)]

        memory = Memory()
        memory.size = ct.sizeof(memory)
        handles = DWORD()
        process = HANDLE(-1)  # Windows pseudo-handle for the current process.
        if not ct.windll.psapi.GetProcessMemoryInfo(process, ct.byref(memory), memory.size):
            raise ct.WinError()
        if not ct.windll.kernel32.GetProcessHandleCount(process, ct.byref(handles)):
            raise ct.WinError()
        sample.update(rss_bytes=memory.rss, handles=handles.value)
    elif os.path.exists('/proc/self/statm'):
        with open('/proc/self/statm', encoding='ascii') as source:
            sample.update(rss_bytes=int(source.read().split()[1]) * os.sysconf('SC_PAGE_SIZE'),
                          handles=len(os.listdir('/proc/self/fd')))
    return sample


@pytest.mark.asyncio
async def test_neutral_frames_and_same_browser_handoffs(tmp_path):
    cycles = int(os.getenv('V11_SOAK_CYCLES', '24'))
    assert 2 <= cycles <= 720
    frames = 500
    control, adapter, client, clock = await rig()
    run = OperatorRun(client.window)
    state = SimpleNamespace(control=control, operator_run=run, real_control_session_ended=run,
                            teleop_owner=None, teleop_owner_lock=asyncio.Lock(),
                            teleop_sender_tasks=set(), latest=control.latest)
    recorder = CommissioningRecorder(tmp_path, {'injected': True})
    control.recorder = recorder
    cookie = b''
    replies = high_water = 0

    async def page():
        sequence = -1

        async def receive():
            nonlocal sequence, high_water
            sequence += 1
            if sequence == 0:
                return {'type': 'websocket.connect'}
            if sequence > 1:
                assert control.latest.snapshot().frame.seq == sequence - 1
                await control.tick()
                high_water = max(high_water, len(recorder._normal))
                if sequence % 20 == 0:
                    # The real file writer has its own wall clock. Pace the
                    # accelerated input instead of exhausting its normal queue.
                    await asyncio.sleep(0)
                    while len(recorder._normal) > recorder.capacity // 2:
                        await asyncio.sleep(.001)
            if sequence > frames:
                return {'type': 'websocket.disconnect', 'code': 1000}
            # A synthetic 400 ms burst must not age an in-flight display
            # read by 400 ms during one event-loop turn.
            while adapter._snapshot_calls.active:
                await asyncio.sleep(0)
            clock.advance_ms(20)
            sample = frame(sequence, False, session_id='quest-soak', client_mono_ms=20*sequence)
            return {'type': 'websocket.receive', 'text': sample.model_dump_json()}

        async def send(message):
            nonlocal cookie, replies
            if message['type'] == 'websocket.accept' and not cookie:
                cookie = dict(message['headers'])[b'set-cookie'].split(b';')[0]
            elif message['type'] == 'websocket.send':
                replies += 1

        socket = WebSocket(dict(type='websocket', app=SimpleNamespace(state=state), scheme='wss',
            headers=[(b'host', b'lab'), (b'origin', b'https://lab'), (b'cookie', cookie)],
            query_string=b'control=operator'), receive, send)
        await teleop_websocket(socket)

    started, cpu = time.perf_counter(), time.process_time()
    tasks_before = asyncio.all_tasks()
    try:
        await recorder.start()
        for cycle in range(1, cycles + 1):
            await asyncio.wait_for(page(), 15)
            assert run.releases == cycle and not run.failed and not run.is_set()
            assert state.teleop_owner is None and not state.teleop_sender_tasks
            assert settled(control, client.window) and not recorder.dropped_normal_events
            assert all(call == ('stop_move',) for call in client.write_calls)
            # Bound the test double's history without changing production buffers.
            client.read_calls.clear()
            client.write_calls.clear()
            if cycle == 1 or cycle == cycles or cycle % 12 == 0:
                sample = resources()
                if cycle == 1:
                    baseline = sample
                print('V11_SOAK_SAMPLE', json.dumps(dict(cycle=cycle, **sample)))
                assert sample['tasks'] == baseline['tasks']
                assert sample['pool_workers'] <= sample['pool_limit']
                added_workers = sample['pool_workers'] - baseline['pool_workers']
                assert sample['threads'] <= baseline['threads'] + added_workers
                if 'handles' in sample:
                    # Windows thread handles grow during default executor warmup.
                    assert sample['handles'] <= baseline['handles'] + 4 * added_workers + 8
                    assert sample['rss_bytes'] <= baseline['rss_bytes'] + 32 * 1024**2
        run.set()
    finally:
        try:
            await adapter.disconnect()
        finally:
            await recorder.close()
    assert not (asyncio.all_tasks() - tasks_before)
    assert client.window.native_entries['connect'] == 1 and not client.window.write_failed
    assert not adapter._motion_calls.unknown_methods and not adapter._snapshot_calls.unknown_methods
    elapsed, used = time.perf_counter() - started, time.process_time() - cpu
    with recorder.jsonl_path.open(encoding='utf8') as source:
        counts = Counter(json.loads(line)['kind'] for line in source)
    print('V11_SOAK_SUMMARY', json.dumps(dict(owners=cycles, frames=counts['vr_frame'],
          input_seconds=cycles*frames/50, wall_s=round(elapsed, 3), cpu_s=round(used, 3),
          replies=replies, queue_max_observed=high_water, log_bytes=recorder.jsonl_path.stat().st_size,
          dropped=recorder.dropped_normal_events, injected_stops=client.window.native_entries['stop_move'])))
    assert counts['session_started'] == counts['session_ended'] == 1
    assert counts['vr_frame'] == cycles * frames and replies >= cycles
    assert not recorder.fatal_error and not recorder.dropped_normal_events
