"""Evaluate the first recorded planning feedback after each down-grasp request."""
from argparse import ArgumentParser
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from app.commissioning.finite_position_site import MdhPositionModel
from app.control.cartesian_pvat_reference import MdhReferenceModel
from app.control.docker_grasp_session import grasp_orientations
from app.control.real_arm_sweep import make_real_sweep_workspace
from candidates.tool import ToolGeometry


def replay(admission, stream):
    cfg = SimpleNamespace(**admission['settings_binding'])
    cfg.expected_tcp = SimpleNamespace(**cfg.expected_tcp)
    model = MdhPositionModel.from_settings(cfg)
    if model.model_sha256 != admission['model_sha256']:
        raise ValueError('model_mismatch')
    p, q = model.forward(cfg.teleop_ready_q)
    ik = MdhReferenceModel(model.tool,
                           np.add(cfg.soft_joint_min_rad, cfg.joint_limit_margin_rad),
                           np.subtract(cfg.soft_joint_max_rad, cfg.joint_limit_margin_rad))
    geometry = ToolGeometry(model, ik, make_real_sweep_workspace(cfg,p), grasp_orientations(q)[1])
    pending = None
    for line in stream:
        row = json.loads(line)
        if row['kind'] == 'finite_position_input' and row.get('grasp_pose') == 'top':
            if pending is not None:
                raise ValueError('missing_pose_feedback')
            pending = row
        if (pending is None or row['kind'] != 'robot_kinematics'
                or row['snapshot_read_purpose'] != 'position_progress'
                or row['snapshot_read_started_ns'] < pending['received_ns']):
            continue
        if row['snapshot_read_started_ns'] - pending['received_ns'] > 200_000_000:
            raise ValueError('unmatched_pose_feedback')
        start = row['actual_q']
        plan = geometry.downward(start, search_inward=True)
        anchor = model.forward(start)[0]
        for sign in (-1,1):
            q = start
            for _ in range(10):
                q = geometry.roll(q, q, anchor, sign)
        yield dict(seq=pending['input_seq'], generation=pending['generation'],
                   inward_mm=round(plan.withdrawal_m*1000) if plan else None,
                   rotation_segments=len(plan.turn) if plan else None,
                   roll_both_directions=True)
        pending = None
    if pending is not None:
        raise ValueError('missing_pose_feedback')


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('admission', type=Path)
    parser.add_argument('log', type=Path)
    args = parser.parse_args()
    with args.log.open(encoding='utf-8-sig') as stream:
        for result in replay(json.loads(args.admission.read_text(encoding='utf-8-sig')), stream):
            print(json.dumps(result),flush=True)
