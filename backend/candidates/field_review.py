"""Review a prior session and site geometry locally. No SDK or dispatch."""
from __future__ import annotations

import argparse
from collections import Counter, deque
import json
import math
from pathlib import Path
from types import SimpleNamespace
from app.commissioning.finite_position_site import MdhPositionModel
from candidates.field_glide import FieldPlanner, sweep_only
from scipy.spatial.transform import Rotation
from candidates.replay import run, site


def arc_review(settings,model,workspace):
    q0=settings.teleop_ready_q
    _,ori=model.forward(q0)
    peaks=[]
    for direction in (-1,1):
        for offset in (0.,.40,.80,1.20):
            q=(q0[0]-offset*direction,*q0[1:])
            p=model.forward(q)[0]
            planner=FieldPlanner(settings,model,workspace,ori,acceleration=9.)
            r=math.hypot(*p[:2])
            rate=(direction*.46/r,0,0,0,0,0)
            for i in range(32):
                planner.observe(i*.02,p,(direction*.044*i,0.,0.))
            result=planner.plan(.62,.61,q,q,rate)
            if not result or result.joints[1:]!=tuple(q[1:]):
                raise ValueError('invalid_field_arc:'+planner.reason)
            arc=r*direction*(result.joints[0]-q[0])
            if not .1999<=arc<=.200001:
                raise ValueError('full_arc_not_exercised')
            peaks.append(arc)
            for i in range(1,6):
                planner.observe(.62+i*.02,p,(direction*(31*.044-.035*i),0.,0.))
            back=planner.plan(.72,.71,q,q,rate)
            if (not back or not back.reversing or back.lead>.018001 or
                    direction*(back.joints[0]-q[0])>=0):
                raise ValueError('bad_reversal')
            planner.release()
            if planner.plan(.83,.82,q,q,rate) is not None:
                raise ValueError('post_release_goal')
    return dict(geometry_cases=len(peaks),peak_arc_mm=round(1000*max(peaks),3),
                reverse_and_release_checks=len(peaks))


def review(admission,trace):
    binding=json.loads(admission.read_text(encoding='utf-8-sig'))
    workspace=site(binding)
    settings=SimpleNamespace(**binding['settings_binding'])
    settings.expected_tcp=SimpleNamespace(**settings.expected_tcp)
    model=MdhPositionModel.from_settings(settings)
    data=arc_review(settings,model,workspace)
    data['hand_direction_replay']=run(workspace,trace)['counts']
    samples={}
    stats=Counter()
    recent={}
    cross=deque()
    candidates=[]
    with trace.open(encoding='utf-8-sig') as src:
        for line in src:
            e=json.loads(line)
            if e['kind']=='finite_position_input':
                hand=e.get('relative_sweep')
                if e['event']=='release' or hand is None:
                    cross.clear()
                    continue
                t=e['received_ns']
                cross.append((t,hand[1:]))
                while len(cross)>1 and cross[1][0]<=t-120_000_000:
                    cross.popleft()
                if t-cross[0][0]>=100_000_000:
                    recent[t]=max(math.dist(x[1],hand[1:]) for x in cross)
            if e['kind']=='robot_kinematics':
                samples[e['snapshot_read_started_ns']]=e
            if e['kind']!='real_sweep_towardj_target' or e.get('tool_spin'):
                continue
            candidates.append(e)
    # This is an eligibility check at the old slots, not a prediction of
    # the controller response to an alternative history of commands.
    for e in candidates:
        s=samples[e['sample_ns']]
        stats['samples']+=1
        if math.dist(s['actual_tcp']['p'],model.forward(s['actual_q'])[0])>.0005:
            stats['fk_error_over_half_mm']+=1
        deviation=max(abs(a-b) for a,b in zip(s['actual_q'][1:],s['target_q'][1:],strict=True))
        if deviation>1e-5:
            stats['j2_j6_not_aligned_for_extended_arc']+=1
        p=s['actual_tcp']['p']
        goal=e['desired_p']
        arc=abs(workspace.heading(goal)-workspace.heading(p))*math.hypot(*p[:2])
        if arc>.130:
            stats['large_yaw_gap']+=1
            if math.hypot(p[2]-goal[2],math.hypot(*p[:2])-math.hypot(*goal[:2]))<=.004:
                stats['large_yaw_low_cross_error']+=1
                if deviation<=1e-5:
                    stats['also_joint_aligned']+=1
            transverse=math.hypot(p[2]-goal[2],math.hypot(*p[:2])-math.hypot(*goal[:2]))
            if not sweep_only(arc,transverse,recent.get(e['input_ns'])):
                continue
            stats['yaw_only_geometry_candidates']+=1
            q=s['actual_q']
            point,quat=model.forward(q)
            heading=workspace.heading(point)
            ref=Rotation.from_rotvec([0.,0.,-heading])*Rotation.from_quat(quat)
            planner=FieldPlanner(settings,model,workspace,ref.as_quat(),acceleration=9.)
            radius=math.hypot(*point[:2])
            turn=workspace.heading(goal)-heading
            if abs(turn)*radius<.200:
                continue
            stats['at_least_200mm_gap']+=1
            end=(q[0]+math.copysign(.200/radius,turn),*q[1:])
            if planner.extended_arc(q,s['target_q'],end):
                stats['geometry_admits_200mm']+=1
    if not stats['samples'] or stats['samples']!=data['hand_direction_replay']['slots']:
        raise ValueError('missing_matched_telemetry')
    data['archived_slots']=dict(stats)
    return data


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('admission',type=Path)
    cli.add_argument('trace',type=Path)
    args=cli.parse_args()
    print(json.dumps(review(args.admission,args.trace),indent=2))
