import json

import pytest

from scripts.align_sweep_kinematics import align, align_owned_feedback
from scripts.sweep_kinematics_capture import INTERVAL_MS, capture


@pytest.mark.parametrize('nested_tcp', [False, True])
async def test_capture_only_subscribes_to_kinematics_and_records_receive_clock(tmp_path, nested_tcp):
    xyz = dict(x=.1, y=.2, z=.3)
    messages = iter([json.dumps(dict(
        actual_joint_pose=[0.] * 6, actual_joint_speed=[.1] * 6,
        target_joint_speed=[.2] * 6, actual_tcp_pose=dict(position=xyz, rotation={}) if nested_tcp else xyz,
    )), None])
    calls = []

    class Client:
        async def subscribe(self, name, options):
            calls.append((name, json.loads(options)))
            return self

        async def next(self):
            return next(messages)

    log = tmp_path / 'capture.jsonl'
    count = await capture(Client(), log, stopped=lambda: False, clock=lambda: 123)
    assert count == 1
    assert calls == [('kin_data', {'interval_min': INTERVAL_MS, 'interval_max': INTERVAL_MS})]
    sample = json.loads(log.read_text(encoding='utf8'))
    assert sample == dict(received_host_ns=123, actual_q=[0.] * 6, actual_qd=[.1] * 6,
                          target_qd=[.2] * 6, actual_p=[.1, .2, .3])


async def test_capture_stops_on_invalid_observation_without_retry(tmp_path):
    class Client:
        async def subscribe(self, *_):
            return self

        async def next(self):
            return '{"actual_joint_pose":[NaN]}'

    log = tmp_path / 'invalid.jsonl'
    with pytest.raises(ValueError, match='invalid_kinematics_sample'):
        await capture(Client(), log, stopped=lambda: False)
    assert log.read_bytes() == b''


def test_alignment_excludes_feedback_received_during_the_rpc():
    def command(start, end, motion, target):
        return dict(kind='real_sweep_towardj_target', generation=1, input_seq=motion, input_ns=start,
                    motion_id=motion, target_p=[target, 0., 0.],
                    requested_joint_target_rad=[target] * 6,
                    diagnostic_timing=dict(clock='time.perf_counter_ns',
                                           sdk_await_started_ns=start, sdk_await_completed_ns=end))

    def sample(stamp, x):
        return dict(received_host_ns=stamp, actual_p=[x, 0., 0.],
                    actual_q=[x] * 6, actual_qd=[.1] * 6, target_qd=[.2] * 6)

    rows = align([command(100, 110, 1, .1), command(200, 210, 2, .2)],
                 [sample(190, .05), sample(205, .07), sample(215, .08), sample(220, .09)])
    row = rows[1]
    assert row['previous_motion_id'] == 1
    assert row['before_received_ns'] == 190
    assert row['after_received_ns'] == 215
    assert row['before_old_tcp_remaining_mm'] == pytest.approx(50.)
    assert row['after_old_tcp_remaining_mm'] == pytest.approx(20.)
    assert row['after_2_received_ns'] == 220
    assert row['before_actual_j1_radps'] == .1
    assert row['after_target_j6_radps'] == .2
    release = dict(kind='finite_position_input',event='release',generation=1,received_ns=170)
    rows = align([command(100, 110, 1, .1), release, command(200, 210, 2, .2)],
                 [sample(190, .05), sample(215, .08)])
    assert rows[1]['previous_motion_id'] is None
    assert 'before_old_tcp_remaining_mm' not in rows[1]


def test_expired_observer_never_loads_native_sdk(tmp_path, monkeypatch):
    from datetime import UTC, datetime, timedelta
    from threading import Event
    from scripts import real_robot_finite_position as single
    from scripts.sweep_kinematics_capture import record_from_approved_launcher

    def forbidden():
        pytest.fail('expired observer tried to load the SDK')

    monkeypatch.setattr(single.identity,'require_execution_runtime',lambda: None)
    monkeypatch.setattr(single,'load_sdk',forbidden)
    path = tmp_path/'sweep-kinematics.jsonl'
    record_from_approved_launcher('192.0.2.10', path, Event(), datetime.now(UTC)-timedelta(seconds=1))
    assert not path.exists()
    assert json.loads(path.with_suffix('.status.json').read_text(encoding='utf8'))['samples'] == 0


def test_owned_feedback_keeps_rpc_boundaries_task_and_old_goal():
    def command(start,end,motion):
        return dict(kind='real_sweep_towardj_target', generation=1, input_seq=motion,
                    input_ns=start-1, motion_id=motion, target_p=[.02*motion,0.,0.],
                    requested_joint_target_rad=[.1*motion]*6,
                    diagnostic_timing=dict(clock='time.perf_counter_ns',
                                           sdk_await_started_ns=start,sdk_await_completed_ns=end))

    def read(start,end,motion,position,*,exact=True,purpose='position_progress'):
        timed = dict(kinematics_started_ns=start+2,kinematics_completed_ns=end-2) if exact else {}
        return dict(kind='robot_kinematics', snapshot_read_purpose=purpose, raw_running_motion=motion,
                    actual_tcp={'p':[position,0.,0.]}, actual_q=[position]*6,
                    actual_qd=[.1]*6, target_qd=[.2]*6,
                    diagnostic_timing=dict(clock='time.perf_counter_ns',acquired_ns=start,completed_ns=end,**timed))

    rows = align_owned_feedback([
        command(100,110,1),read(120,129,1,.01),read(140,149,1,.012),
        read(160,169,8,.013),read(172,180,1,.013,purpose='state'),read(190,212,1,.016),
        command(200,210,2),read(215,224,2,.017),
        read(230,240,2,.018,exact=False),command(300,310,3)
    ])
    r = rows[1]
    assert (r['before_rpc_started_ns'],r['before_rpc_completed_ns']) == (142,147)
    assert (r['after_rpc_started_ns'],r['after_rpc_completed_ns']) == (217,222)
    assert r['before_2_rpc_started_ns'] == 122
    assert r['after_2_timing_basis'] == 'owned_grouped_read'
    assert r['before_old_tcp_remaining_mm'] == pytest.approx(8.)
    assert r['after_old_tcp_remaining_mm'] == pytest.approx(3.)
    assert r['before_actual_j1_radps'] == .1 and r['after_target_j6_radps'] == .2
    assert r['owned_feedback_bracket_ms'] == pytest.approx(80/1e6)
    assert 'after_rpc_started_ns' not in rows[2]
