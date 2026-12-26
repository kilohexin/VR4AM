"""Pure J1 benchmark on the pinned, isolated, loopback-only L Master simulator.

No user-supplied address. No AR server, physical SDK fallback or real settings.
Use only a fresh dedicated instance; there is no automatic retry on errors.
"""
import argparse
import asyncio
import json
import math
from pathlib import Path
from time import perf_counter

from app.digital_twin.docker_runtime import (
    docker_settings, ensure_docker_idle, ensure_docker_speed, verify_local_docker,
)
from app.control.docker_grasp_session import ArmSweepWorkspace
from app.robots.lebai_sdk_bridge import connect_docker_simulator_client
from candidates.follow import GripEndpoint, sweep_arc

IMAGE = 'sha256:87e406742de187064c994fc4e5570de1934e92643c31848ce11433201ba38694'


def check(name):
    info = verify_local_docker(name, isolated_test=True)
    if (info['image_id'] != IMAGE or info['target'] != '127.0.0.1'
            or info['port'] != 13030 or not name.startswith('vr4arm-offline-grip-')):
        raise ValueError('isolated_docker_required')
    return info


def demand(case, t):
    # Equal deterministic 20 ms hand samples for all profiles.
    forward = min(1.10, t * 2.2)
    if case == 'turn':
        forward -= min(.55, max(0., t - .50) * 1.10)
    return forward


async def sample(client):
    start = perf_counter()
    k = await client.get_kin_data()
    end = perf_counter()
    q = k['actual_joint_pose']
    v = k['actual_joint_speed']
    p = k['actual_tcp_pose']
    pos = [p[key] for key in ('x', 'y', 'z')]
    if (end-start >= .1 or len(q) != 6 or len(v) != 6
            or not all(map(math.isfinite, [*q, *v, *pos]))):
        raise ValueError('invalid_feedback')
    return (start+end)/2, q, v, pos


async def quiet(client):
    deadline = perf_counter() + 12.
    count = 0
    while perf_counter() < deadline:
        state = await client.get_robot_state()
        if state not in ('IDLE', 'MOVING'):
            raise ValueError('unexpected_state_'+str(state))
        row = await sample(client)
        count = count+1 if state == 'IDLE' and max(map(abs, row[2])) < .002 else 0
        if count >= 3:
            return row
        await asyncio.sleep(.04)
    raise ValueError('unsettled')


async def run_case(client, case, cap, rebase, out):
    ready = list(docker_settings(fixed_grasp_vr=True).lebai.teleop_ready_q)
    await quiet(client)
    await client.movej(ready, 2., 1., 0., 0.)
    await asyncio.sleep(.25)
    _, q, _, start = await quiet(client)
    if max(abs(a-b) for a,b in zip(q, ready, strict=True)) > .002:
        raise ValueError('initial_position')
    w = ArmSweepWorkspace(start)
    r = math.hypot(*start[:2])
    control = GripEndpoint()
    goal = start
    hand = (0., 0., 0.)
    end = {'turn':1.40, 'release':.70, 'long':4.0}[case]
    first = perf_counter()
    out.update(case=case, cap=cap, rebase=rebase, radius=r, samples=[], writes=[], release=end)
    due = first
    last = None
    index = 0
    turn_until = -1.
    while True:
        stamp, q, v, p = await sample(client)
        t = stamp-first
        if (not w.contains_feedback(p) or max(abs(a-b) for a,b in zip(q[1:],ready[1:]))>.002
                or not -.50 < q[0] < 1.40):
            raise ValueError('simulator_path')
        out['samples'].append([t, q[0], v[0], *p])
        now = perf_counter()
        if now >= first+end:
            break
        if now >= due:
            if now-due >= .1:
                raise ValueError('missed_slot')
            while index * .020 <= now-first:
                prev, hand = hand, (demand(case, index*.020), 0., 0.)
                if rebase:
                    goal = control.advance(w, p, goal, hand)
                    if 0 in control.rebased:
                        turn_until = t+.10
                else:
                    goal = w.advance(goal, prev, hand)
                index += 1
            gap = (w.heading(goal)-w.heading(p))*r
            arc = sweep_arc(gap, cap, held=True, reversing=t < turn_until)
            target = q[0]+arc/r
            if abs(target) >= 1.35:
                raise ValueError('simulator_target')
            if last is None or abs(target-last)*r >= .001:
                entry = perf_counter()
                if entry >= first+end:
                    break
                if entry-stamp >= .1:
                    raise ValueError('stale')
                mid = await client.towardj([target,*ready[1:]], 9., 1.5, 0., 0.)
                if type(mid) is not int or mid<=0:
                    raise ValueError('motion_receipt')
                out['writes'].append([entry-first, target, hand[0], gap, mid])
                last = target
            due += .1
        await asyncio.sleep(.010)
    for _ in range(65):
        stamp, q, v, p = await sample(client)
        out['samples'].append([stamp-first, q[0], v[0], *p])
        if stamp-first >= end+1.2:
            break
        await asyncio.sleep(.015)
    await quiet(client)
    out['complete'] = True


async def main(args):
    identity = check(args.container)
    with args.output.open('x', encoding='utf8') as log:
        client = await connect_docker_simulator_client(isolated_test=True)
        if check(args.container) != identity:
            raise ValueError('container_changed')
        await ensure_docker_idle(client)
        await ensure_docker_speed(client)
        if any(abs(x) > 1e-9 for x in (await client.get_tcp()).values()):
            raise ValueError('requires_zero_virtual_tool')
        for run in range(2):
            cases = [(case, cap, True) for cap in (.06,.10,.20)
                     for case in ('long','release','turn')] + [('turn', .06, False)]
            for case, cap, rebase in (cases if run == 0 else reversed(cases)):
                if check(args.container) != identity:
                    raise ValueError('container_changed')
                row = dict(round=run+1, image=IMAGE, complete=False)
                try:
                    await asyncio.wait_for(run_case(client, case, cap, rebase, row), timeout=26.)
                finally:
                    print(json.dumps(row,allow_nan=False),file=log,flush=True)
                print(run+1, case, cap, rebase, len(row['writes']),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--run', action='store_true')
    options = parser.parse_args()
    if options.run:
        asyncio.run(main(options))
    else:
        print('Preview only. Two passes, simulated J1 only. No connection.')
