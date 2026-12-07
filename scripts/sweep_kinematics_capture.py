"""Read-only kinematics subscription for short-window towardj diagnostics."""

import asyncio
from datetime import UTC, datetime
import json
import math
from time import perf_counter_ns


INTERVAL_MS = 35
MAX_SAMPLES = 90_000


def sample_row(message, received_ns):
    def vector(values, size):
        if not isinstance(values, list) or len(values) != size or any(
            type(value) not in (int, float) or not math.isfinite(value) for value in values
        ):
            raise ValueError('invalid_kinematics_sample')
        return values

    try:
        data = json.loads(message)
        tcp = data['actual_tcp_pose']
        if isinstance(tcp, dict):
            tcp = tcp.get('position', tcp)
        return dict(received_host_ns=received_ns,
                    actual_q=vector(data['actual_joint_pose'], 6),
                    actual_qd=vector(data['actual_joint_speed'], 6),
                    target_qd=vector(data['target_joint_speed'], 6),
                    actual_p=vector([tcp[axis] for axis in ('x', 'y', 'z')], 3))
    except (TypeError, KeyError, ValueError, OverflowError):
        raise ValueError('invalid_kinematics_sample') from None


async def capture(client, output, *, stopped, clock=perf_counter_ns):
    if stopped():
        return 0
    options = json.dumps(dict(interval_min=INTERVAL_MS, interval_max=INTERVAL_MS))
    subscription = await asyncio.wait_for(client.subscribe('kin_data', options), 2.)
    count = 0
    with output.open('x', encoding='utf-8', buffering=1) as file:
        while not stopped() and count < MAX_SAMPLES:
            message = await asyncio.wait_for(subscription.next(), .5)
            received_ns = clock()
            if message is None:
                break
            file.write(json.dumps(sample_row(message, received_ns), separators=(',', ':')) + '\n')
            count += 1
    return count


def record_from_approved_launcher(ip, output, stop, expiry):
    """Child process of the approved launcher, with no actuator call path."""
    from scripts import real_robot_finite_position as single

    async def record():
        single.identity.require_execution_runtime()
        if stop.is_set() or datetime.now(UTC) >= expiry:
            return 0
        sdk = single.load_sdk()
        sdk.init()
        if stop.is_set() or datetime.now(UTC) >= expiry:
            return 0
        client = await asyncio.wait_for(sdk.connect(ip, False), 2.)
        return await capture(client, output, stopped=stop.is_set)

    try:
        summary = dict(outcome='completed', samples=asyncio.run(record()))
    except Exception as error:
        summary = dict(outcome='capture_ended', error_type=type(error).__name__)
    output.with_suffix('.status.json').write_text(json.dumps(summary),encoding='utf8')
