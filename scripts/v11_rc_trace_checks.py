"""Read-only gates on the recorded step session. No extrapolated motion."""
from hashlib import sha256
import json
import os
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from app.v11.field_transition import TransitionGuard, transverse_pending


@pytest.fixture(scope="module")
def trace():
    path=Path(os.environ['V11_STEP_TRACE'])
    digest=sha256()
    reads={}
    commands=[]
    with path.open('rb') as source:
        for line in source:
            digest.update(line)
            e=json.loads(line.decode('utf-8-sig'))
            if e['kind']=='real_sweep_towardj_target':
                commands.append(e)
            elif e['kind']=='robot_kinematics':
                reads[e['snapshot_read_started_ns']]=NS(**e)
    assert digest.hexdigest()=='bb8486daf2161efc2194da1986e7b1dc1b7ad8a08f81d86ff73631010861ea61'
    assert len(commands)==1168
    return reads,commands


def test_transition_guard_on_original_samples(trace):
    reads,cmds=trace
    reports={}
    for prior,current in zip(cmds,cmds[1:]):
        ident=current['motion_id']
        if ident not in (2145,2398,2595):
            continue
        sample=reads[current['sample_ns']]
        probe=TransitionGuard()
        probe.aim_kind=current['lead_kind']
        if prior['lead_kind'] in ('spatial','slide') and current['generation']==prior['generation']:
            probe._transition_goal=prior['requested_joint_target_rad']
        deferred=probe.defer_transfer(sample)
        reports[ident]=deferred
        print('transition',prior['motion_id'],prior['lead_kind'],ident,probe.aim_kind,'defer',deferred)
    assert reports[2595]


def test_mixed_waypoint_outstanding_at_handoff(trace):
    reads,cmds=trace
    prior,current=[row for row in cmds if row['motion_id'] in (2593,2595)]
    assert prior['generation']==current['generation']
    assert prior['lead_kind']=='spatial' and current['lead_kind']=='pivot'
    assert transverse_pending(reads[current['sample_ns']],prior['requested_joint_target_rad'])
