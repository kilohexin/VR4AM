"""Offline Grip admission audit. No native client or controller connection.

Run once per field package on the SAME trace. The probe isolates intent
replacement at feedback completion, not robot motion, IK or actual writes.
"""
from bisect import bisect_right
from collections import Counter, defaultdict
from dataclasses import replace
from pathlib import Path
from statistics import median
import argparse
import json
import sys


def holds(inputs):
    groups = []
    previous = None
    for row in inputs:
        if row['event'] != 'held' or row.get('relative_sweep') is None or row.get('spin'):
            previous = None
            continue
        if (previous is None or row['generation'] != previous['generation']
                or row['input_seq'] != previous['input_seq'] + 1):
            groups.append([])
        groups[-1].append(row)
        previous = row
    return groups


def summarize(events, groups):
    commands = [r for r in events['real_sweep_towardj_target'] if not r.get('tool_spin')]
    starts = {r['input_ns']: r['started_ns'] for r in commands}
    intervals = []
    blocks = Counter()
    for row in commands:
        blocks.update(row['blocks_after_previous_target'])
    for group in groups:
        sent = sorted(starts[h['received_ns']] for h in group if h['received_ns'] in starts)
        intervals.extend((b-a)/1e6 for a,b in zip(sent,sent[1:]))
    return dict(commands=len(commands), held=sum(map(len,groups)), intervals=len(intervals),
                over_200=sum(t > 200 for t in intervals),
                median_gap_ms=round(median(intervals),2) if intervals else None,
                skips_before_recorded_writes=blocks,
                outcomes=Counter(r['outcome'] for r in events['field_grip_sync']),
                gaps=len(events['real_sweep_continuous_input_gap']))


def windows(events, groups, cost_ns):
    """Only continuous holds with fresh input AND feedback at both ends.

    Anchor probes at actual completed position reads, independently of whether
    the dispatch slot was due. Exclude releases, gaps and missing future samples.
    """
    from app.control.finite_position_types import INPUT_NS
    reads = sorted((r['snapshot_read_completed_ns'],r['snapshot_read_started_ns'])
                   for r in events['robot_kinematics'] if r['snapshot_read_purpose']=='position_progress')
    for group in groups:
        stamps = [r['received_ns'] for r in group]
        for start, capture in reads:
            end = start + cost_ns
            if start < stamps[0] or end > stamps[-1] or not 0 <= end-capture < INPUT_NS:
                continue
            i = bisect_right(stamps,start)-1
            j = bisect_right(stamps,end)-1
            if end-stamps[i] < INPUT_NS:
                yield tuple(group[i]['relative_sweep']),tuple(group[j]['relative_sweep'])


def audit(package, trace):
    from app.v11 import field_session
    from tests.control.test_field_grip_sync import Drive
    if Path(field_session.__file__).resolve() != package/'backend/app/v11/field_session.py':
        raise RuntimeError('unexpected field source')
    cls = getattr(field_session,'DirectFieldSession',field_session.FieldGlideSession)
    drive = Drive(cls)
    events = defaultdict(list)
    with trace.open(encoding='utf8') as f:
        for line in f:
            row = json.loads(line)
            events[row['kind']].append(row)
    groups = holds(events['finite_position_input'])
    result = summarize(events,groups)
    result['policy'] = cls.__name__
    # Healthy paired heartbeat, no change of authority. Only vary the sweep
    # available to the actual field predicate, keeping the planned input fixed.
    for ms in (5, 15, 27, 40):
        checks = Counter()
        for initial, latest in windows(events,groups,ms*1_000_000):
            planned = replace(drive.old,sweep=initial)
            drive.s.gate.latest = planned
            checks['probes'] += 1
            checks['unchanged_ok'] += int(drive.s._motion_intent_current(planned))
            drive.s.gate.latest = replace(planned,sweep=latest)
            checks['new_values'] += int(latest!=initial)
            checks['latest_ok'] += int(drive.s._motion_intent_current(planned))
        result[str(ms)+'ms'] = dict(checks)
    return result


if __name__=='__main__':
    def offline(event,args):
        if event in ('socket.connect','socket.bind','socket.sendto','socket.getaddrinfo') or (
                event=='import' and args[0].split('.')[0]=='lebai_sdk'):
            raise RuntimeError('offline audit only')
    sys.addaudithook(offline)
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package',type=Path)
    parser.add_argument('trace',type=Path)
    args = parser.parse_args()
    package = args.package.resolve(strict=True)
    if package.parent != (root/'web/.tmp').resolve() or not package.name.startswith('field200-'):
        parser.error('expected local field package')
    sys.path[:0] = [str(package/'backend'),str(package),str(root/'backend'),str(root)]
    print(json.dumps(audit(package,args.trace)))
