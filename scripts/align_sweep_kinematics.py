"""Align closed towardj logs with owned snapshot or same-host subscription feedback."""

import argparse
from bisect import bisect_left, bisect_right
import csv
import json
import math
from pathlib import Path
import statistics


COMMANDS = {'real_sweep_towardj_target', 'docker_grasp_target'}
CLOCK = 'time.perf_counter_ns'
MAX_OWNED_SAMPLE_GAP_NS = 250_000_000


def command_windows(session):
    commands = []
    releases = []
    for row in session:
        if row.get('kind') == 'finite_position_input' and row.get('event') == 'release':
            releases.append(row)
        if row.get('kind') not in COMMANDS:
            continue
        timing = row['diagnostic_timing']
        start, end = timing['sdk_await_started_ns'], timing['sdk_await_completed_ns']
        if timing['clock'] != CLOCK or not 0 <= start <= end:
            raise ValueError('unusable_sdk_clock')
        commands.append((start, end, row))
    commands.sort(key=lambda entry: entry[0])
    if any(a[1] >= b[0] for a, b in zip(commands, commands[1:])):
        raise ValueError('overlapping_command_windows')
    return commands, releases


def continues_grip(previous, current, releases):
    return (previous is not None and previous['generation'] == current['generation']
            and previous['input_seq'] < current['input_seq']
            and not any(r['generation'] == current['generation']
                        and previous['input_ns'] <= r['received_ns'] <= current['input_ns'] for r in releases))


def put_motion_fields(output, label, sample, old, new):
    if old is not None:
        output[f'{label}_old_tcp_remaining_mm'] = 1000*math.dist(sample['actual_p'],old['target_p'])
        output[f'{label}_old_joint_remaining_rad'] = math.dist(
            sample['actual_q'],old['requested_joint_target_rad'])
    output[f'{label}_new_tcp_remaining_mm'] = 1000*math.dist(sample['actual_p'],new['target_p'])
    for side in ('actual','target'):
        rates = sample[side+'_qd']
        output[f'{label}_{side}_speed_radps'] = math.hypot(*rates)
        for joint, rate in enumerate(rates, 1):
            output[f'{label}_{side}_j{joint}_radps'] = rate


def align(session, samples):
    commands, releases = command_windows(session)
    stamps = [s['received_host_ns'] for s in samples]
    if any(a >= b for a, b in zip(stamps, stamps[1:])):
        raise ValueError('nonmonotonic_observer_clock')
    results = []
    for i, (start, end, row) in enumerate(commands):
        previous = commands[i-1] if i else None
        same_gesture = previous and continues_grip(previous[2],row,releases)
        previous_end = previous[1] if same_gesture else start-60_000_000
        next_start = commands[i+1][0] if i+1 < len(commands) else end+60_000_000
        before_limit, after_limit = bisect_left(stamps, start), bisect_right(stamps, end)
        earliest = bisect_right(stamps, max(previous_end, start-60_000_000))
        latest = bisect_left(stamps, min(next_start, end+60_000_000))
        before = samples[max(earliest, before_limit-2):before_limit]
        after = samples[after_limit:min(latest, after_limit+2)]
        old = previous[2] if same_gesture and previous[2]['motion_id'] is not None else None
        output = dict(request=i+1, generation=row['generation'], motion_id=row['motion_id'],
                      previous_motion_id=old['motion_id'] if old else None,
                      input_seq=row['input_seq'], entered_host_ns=start, returned_host_ns=end,
                      ignored_during_rpc=after_limit-before_limit,
                      timing_basis='host_receive_only_grip_state_unverified')
        if row['motion_id'] is None:
            results.append(output)
            continue
        if before and after:
            output['receive_bracket_ms'] = (after[0]['received_host_ns']-before[-1]['received_host_ns'])/1e6
        for label, sample in [*zip(('before','before_2'),reversed(before)), *zip(('after','after_2'),after)]:
            stamp = sample['received_host_ns']
            output[f'{label}_received_ns'] = stamp
            output[f'{label}_from_entry_ms'] = (stamp-start)/1e6
            output[f'{label}_from_return_ms'] = (stamp-end)/1e6
            put_motion_fields(output,label,sample,old,row)
        results.append(output)
    return results


def align_owned_feedback(session):
    commands, releases = command_windows(session)
    reads = []
    for row in session:
        if row.get('kind')!='robot_kinematics' or row.get('snapshot_read_purpose')!='position_progress':
            continue
        t = row.get('diagnostic_timing') or {}
        if t.get('clock') != CLOCK:
            continue
        group_start, group_end = t['acquired_ns'], t['completed_ns']
        exact = 'kinematics_started_ns' in t and 'kinematics_completed_ns' in t
        start = t['kinematics_started_ns'] if exact else group_start
        end = t['kinematics_completed_ns'] if exact else group_end
        if 0 <= group_start <= start <= end <= group_end:
            reads.append((group_start, group_end, start, end, exact, row))
    reads.sort(key=lambda r:r[0])
    starts = [r[0] for r in reads]
    results = []
    for i,(start,end,command) in enumerate(commands):
        previous = commands[i-1] if i else None
        next_start = commands[i+1][0] if i+1<len(commands) else end+MAX_OWNED_SAMPLE_GAP_NS
        old = (previous[2] if previous and continues_grip(previous[2],command,releases)
               and previous[2]['motion_id'] is not None else None)
        lower = max(start-MAX_OWNED_SAMPLE_GAP_NS,previous[1]) if previous else start-MAX_OWNED_SAMPLE_GAP_NS
        upper = min(end+MAX_OWNED_SAMPLE_GAP_NS,next_start)
        motion_id = command['motion_id']
        before = [r for r in reads[bisect_right(starts,lower):bisect_left(starts,start)]
                  if r[1]<start and (r[5]['raw_running_motion']==old['motion_id'] if old else r[5]['raw_running_motion'] is None)]
        after = [r for r in reads[bisect_right(starts,end):bisect_left(starts,upper)]
                 if r[1]<upper and motion_id is not None and r[5]['raw_running_motion']==motion_id]
        output = dict(request=i+1,generation=command['generation'],input_seq=command['input_seq'],
                      motion_id=motion_id,previous_motion_id=old['motion_id'] if old else None,
                      grasp_pose=command.get('grasp_pose'),tool_spin=command.get('tool_spin'),
                      entered_host_ns=start,returned_host_ns=end,
                      before_available=bool(before),after_available=bool(after))
        for label,read in [*zip(('before','before_2'),reversed(before[-2:])), *zip(('after','after_2'),after[:2])]:
            _,_,began,completed,exact,sample = read
            output[f'{label}_rpc_started_ns'] = began
            output[f'{label}_rpc_completed_ns'] = completed
            output[f'{label}_timing_basis'] = 'owned_kinematics_rpc' if exact else 'owned_grouped_read'
            output[f'{label}_motion_id'] = sample['raw_running_motion']
            put_motion_fields(output,label,{**sample,'actual_p':sample['actual_tcp']['p']},old,command)
        if before and after:
            output['owned_feedback_bracket_ms'] = (after[0][3]-before[-1][2])/1e6
            output['owned_feedback_midpoint_ms'] = (sum(after[0][2:4])-sum(before[-1][2:4]))/2e6
        results.append(output)
    return results


def read_jsonl(path):
    with path.open(encoding='utf8') as source:
        return [json.loads(line) for line in source if line.strip()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('kinematics',type=Path,nargs='?')
    parser.add_argument('output_csv',type=Path)
    parser.add_argument('--owned-feedback',action='store_true')
    args = parser.parse_args()
    if args.owned_feedback == (args.kinematics is not None):
        parser.error('select --owned-feedback or provide the subscription JSONL')
    session = read_jsonl(args.session)
    results = align_owned_feedback(session) if args.owned_feedback else align(session,read_jsonl(args.kinematics))
    if not results:
        parser.error('no towardj writes in this session')
    keys = list(dict.fromkeys(key for row in results for key in row))
    with args.output_csv.open('x',encoding='utf-8-sig',newline='') as output:
        writer = csv.DictWriter(output,fieldnames=keys)
        writer.writeheader()
        writer.writerows(results)
    if args.owned_feedback:
        brackets = [row['owned_feedback_bracket_ms'] for row in results if 'owned_feedback_bracket_ms' in row]
        exact_pairs = sum(row.get('before_timing_basis')==row.get('after_timing_basis')=='owned_kinematics_rpc'
                          for row in results)
        print(json.dumps(dict(commands=len(results),paired=len(brackets),exact_rpc_pairs=exact_pairs,
                              median_host_bracket_ms=statistics.median(brackets) if brackets else None,
                              timing_basis='owned_host_rpc_windows')))
        return
    brackets = [row['receive_bracket_ms'] for row in results if 'receive_bracket_ms' in row]
    print(json.dumps(dict(commands=len(results),paired=len(brackets),
                          median_receive_bracket_ms=statistics.median(brackets) if brackets else None,
                          timing_basis='host_receive_only_no_controller_sample_timestamps')))


if __name__ == '__main__':
    main()
