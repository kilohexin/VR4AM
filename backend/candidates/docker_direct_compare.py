"""Offline pure J1 A/B. Identical fixed origin, receipt fence and B profile."""
import argparse
import asyncio
import json
import math
from pathlib import Path

import numpy as np

from app.commissioning.qpc_event_loop import new_qpc_loop
from app.control.docker_grasp_session import SWEEP_TARGET_DELTA_M
from app.digital_twin.docker_runtime import ensure_docker_idle, ensure_docker_speed
from app.robots.lebai_sdk_bridge import connect_docker_simulator_client
from candidates.chase200 import FRESH, MAX_LEAD, SLOT, Proposal
from candidates.docker_fixed_grip import trial, summary, waveform
from candidates.docker_sweep import check
from candidates.fixed_grip import FixedPlanner, GripOwner


from candidates.direct_follow import DirectYaw


def metrics(row):
    data=summary(row)
    series=np.array(row['samples'])
    t,q,v=series[:,:3].T
    rad=math.hypot(*series[0,3:5])
    case=row['case']
    goals=row['goals']
    data['unclipped']=sum(abs(w[2]-goal)<1e-6 for w,goal in zip(row['writes'],goals,strict=True))
    if case in ('short','hold','gap'):
        target=waveform(case,3.5)
        first=target/2.45
        data['catch_ms']=round((t[np.flatnonzero(abs(q-target)<.01)[0]]-first)*1000)
        grid=np.arange(0.,1.8 if case=='short' else 3.5,.02)
        data['mean_gap_mm']=round(np.mean(abs(np.interp(grid,t,q)-np.minimum(2.45*grid,target)))*rad*1000,1)
        if case=='hold':
            # Fixed time grid over the central 60% of measured travel.
            a,b=[t[np.flatnonzero(q>=f*target)[0]] for f in (.2,.8)]
            speed=np.interp(np.arange(a,b,.02),t,v)*rad*1000
            data['mid_mean_mm_s']=round(np.mean(speed))
            data['mid_std_mm_s']=round(np.std(speed))
    if case=='reverse':
        data['forward_after_turn_mm']=round((max(q[t>=.7])-np.interp(.70,t,q))*rad*1000,1)
    return data


async def main(args):
    identity=check(args.container)
    with args.output.open('x',encoding='utf8') as log:
        client=await connect_docker_simulator_client(isolated_test=True)
        if check(args.container)!=identity:
            raise ValueError('admission_changed')
        await ensure_docker_idle(client)
        await ensure_docker_speed(client)
        if any(abs(x)>1e-9 for x in (await client.get_tcp()).values()):
            raise ValueError('zero_virtual_tool_required')
        owner=GripOwner()
        profiles=[('dynamic',FixedPlanner),('direct',DirectYaw)]
        if args.brake:
            from candidates.direct_brake import BrakeYaw
            profiles=[('direct',DirectYaw),('brake',BrakeYaw)]
        if args.turn_only:
            from candidates.direct_brake import TurnBrakeYaw
            profiles=[('direct',DirectYaw),('turn',TurnBrakeYaw)]
        for n in (1,2):
            for name in ('short','hold','reverse','early','late','gap'):
                for mode,cls in profiles if n==1 else reversed(profiles):
                    if check(args.container)!=identity:
                        raise ValueError('admission_changed')
                    row=dict(case=name,round=n,mode=mode)
                    try:
                        await asyncio.wait_for(trial(client,row,owner,cls),timeout=24.)
                        row['metrics']=metrics(row)
                        print(n,mode,name,row['metrics'],flush=True)
                    finally:
                        print(json.dumps(row,allow_nan=False),file=log,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container',required=True)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--run',action='store_true')
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--brake',action='store_true',help='Compare direct to the offline J1 brake candidate')
    modes.add_argument('--turn-only',action='store_true',help='Keep direct cruise and brake only for a turn')
    args=parser.parse_args()
    if args.run:
        with asyncio.Runner(loop_factory=new_qpc_loop) as runner:
            runner.run(main(args))
    else:
        print('Preview only. Isolated Docker, two paired passes of six yaw inputs.')
