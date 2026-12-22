"""Read one archived session.jsonl. No SDK, network or controller access."""
from collections import Counter
import json
from pathlib import Path
from statistics import median
import sys


def audit(stream):
    counts = Counter()
    by_type = Counter()
    distances, intervals, response = [], [], []
    faults, revocations, arrivals, gaps = [], [], [], []
    previous = pending = released = neutral = None
    attempts = 0
    for event in stream:
        kind = event['kind']
        counts[kind] += 1
        if kind == 'robot_state_sample':
            fault = event['state'].get('fault')
            if fault and fault not in faults:
                faults.append(fault)
            if fault:
                pending = previous = None
        elif kind == 'sweep_prepare_revoked':
            revocations.append(event.get('frame_age_ms'))
        elif kind == 'sweep_headset_arrival_gap':
            arrivals.append({key: event.get(key) for key in
                             ('arrival_gap_ms', 'client_gap_ms', 'delivery_excess_ms')})
        elif kind == 'real_sweep_continuous_input_gap':
            previous = released = neutral = None
            age = event.get('headset_age_ms')
            pending = dict(generation=event['generation'], entered_steps=event['entered_steps'],
                           input_age_ms=event['input_age_ms'], headset_age_ms=age,
                           fresh_headset=age is not None and 0 <= age < 100,
                           resumed_after_regrip=False)
            gaps.append(pending)
        elif kind == 'finite_position_input':
            if event.get('event') == 'release':
                previous = neutral = None
                released = event['generation']
            elif (pending and event.get('event') == 'held' and released == event['generation']
                  and event.get('relative_sweep') == [0, 0, 0]):
                neutral = released
        elif kind in ('preparation_unlocked', 'sweep_prepare_failed'):
            previous = pending = None

        if kind != 'real_sweep_towardj_target' or event.get('tool_spin'):
            continue
        attempts += 1
        if event.get('lead_profile') != 'ar60-spatial-smooth-v1':
            raise ValueError('not an AR60 receipt')
        lead = event['lead_limit_mm']
        length = event['commanded_distance_mm']
        if not (0 < lead <= 60.00001 and 0 <= length <= lead + .00001):
            raise ValueError('lead outside declared bounds')
        if previous is not None and previous['generation'] == event['generation']:
            intervals.append((event['started_ns'] - previous['started_ns']) / 1e6)
        previous = event
        if event['motion_id'] is not None:
            distances.append(length)
            response.append((event['completed_ns'] - event['started_ns']) / 1e6)
            by_type[event['lead_kind']] += 1
            if pending and event['generation'] == neutral:
                pending['resumed_after_regrip'] = True
        pending = None

    return dict(
        attempted=attempts, receipts=len(distances), unconfirmed=attempts-len(distances),
        by_type=dict(by_type), over_18=sum(x > 18.00001 for x in distances),
        over_40=sum(x > 40.00001 for x in distances), near_60=sum(x >= 59 for x in distances),
        max_command_distance_mm=max(distances, default=None),
        median_reply_ms=median(response) if response else None,
        median_interval_ms=median(intervals) if intervals else None,
        intervals_over_200_ms=sum(x > 200 for x in intervals),
        continuity=dict(prepare_revoked_frame_ages_ms=revocations, input_gaps=gaps,
                        arrival_gaps=arrivals, stop_requested_events=counts['stop_requested'],
                        stop_confirmed_events=counts['stop_confirmed'], faults=faults))


if __name__ == '__main__':
    with Path(sys.argv[1]).open(encoding='utf-8-sig') as stream:
        print(json.dumps(audit(json.loads(line) for line in stream), indent=2))
