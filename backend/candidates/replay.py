"""Re-evaluate direction on recorded hand/feedback pairs. No controller or SDK."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from types import SimpleNamespace

from app.commissioning.finite_position_site import MdhPositionModel
from app.control.real_arm_sweep import make_real_sweep_workspace
from candidates.follow import GripEndpoint


def site(admission):
    settings = SimpleNamespace(**admission['settings_binding'])
    settings.expected_tcp = SimpleNamespace(**settings.expected_tcp)
    model = MdhPositionModel.from_settings(settings)
    if model.model_sha256 != admission['model_sha256']:
        raise ValueError('model_mismatch')
    center, _ = model.forward(settings.teleop_ready_q)
    return make_real_sweep_workspace(settings, center)


def evaluate(w, rows):
    """Map the already recorded inputs at their original command slots.

    Compare the next desired heading to the measured heading. The candidate
    does not predict the arm's future feedback after a changed command.
    """
    samples = {}
    previous, goal = None, None
    endpoint = GripEndpoint()
    stats = Counter()
    cases = []
    for e in rows:
        if e['kind'] == 'robot_kinematics':
            samples[e['snapshot_read_started_ns']] = e['actual_tcp']['p']
        elif e['kind'] == 'real_sweep_towardj_target' and not e.get('tool_spin'):
            # Async logging can write hand events newer than this motion. The
            # exact input record is joined before calling this function.
            f = e['matched_input']
            if previous is None or previous['matched_input']['grip'] != f['grip']:
                endpoint.reset()
                goal = e['desired_p']
                endpoint.last = tuple(f['relative_sweep'])
                previous = None
            p = samples[e['sample_ns']]
            raw = f['relative_sweep']
            goal = endpoint.advance(w, p, goal, raw)
            stats['slots'] += 1
            if not w.contains_feedback(goal):
                raise ValueError('endpoint_outside_workspace')
            if previous and previous['lead_kind'] == 'brake' and e['lead_kind'] == 'pivot':
                du = raw[0]-previous['matched_input']['relative_sweep'][0]
                old = w.heading(e['target_p'])-w.heading(p)
                new = w.heading(goal)-w.heading(p)
                if abs(du) > 1/60 and abs(old) > 1/60 and du*old < 0:
                    stats['opposite_after_brake'] += 1
                    still_opposed = du*new < 0 and abs(new) > 1/60
                    stats['opposite_goal_after_rebase'] += int(still_opposed)
                    cases.append(dict(seq=f['input_seq'], generation=f['generation'],
                                      hand_deg=round(math.degrees(du), 2),
                                      original_step_deg=round(math.degrees(old), 2),
                                      new_gap_deg=round(math.degrees(new), 2)))
            previous = e
    return dict(counts=dict(stats), cases=cases)


def run(w, path):
    # Only keep the three relevant types; order by sample/entry, not log flush.
    events = []
    inputs = {}
    grip = 0
    with path.open(encoding='utf-8-sig') as stream:
        for line in stream:
            row = json.loads(line)
            if row['kind'] == 'finite_position_input':
                if row['event']=='release' or row.get('relative_sweep') is None:
                    grip += 1
                else:
                    row['grip'] = (row['generation'], grip)
                    inputs[row['generation'],row['input_seq']] = row
            elif row['kind'] in ('robot_kinematics','real_sweep_towardj_target'):
                events.append(row)
    for e in events:
        if e['kind'] == 'real_sweep_towardj_target' and not e.get('tool_spin'):
            f = inputs[e['generation'],e['input_seq']]
            if f['received_ns'] != e['input_ns']:
                raise ValueError('input_timestamp_mismatch')
            e['matched_input'] = f
    events.sort(key=lambda e:e.get('snapshot_read_started_ns',e.get('started_ns')))
    return evaluate(w, events)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('admission',type=Path)
    parser.add_argument('logs',type=Path,nargs='+')
    args = parser.parse_args()
    workspace = site(json.loads(args.admission.read_text(encoding='utf-8-sig')))
    print(json.dumps([run(workspace,p) for p in args.logs],indent=2))
