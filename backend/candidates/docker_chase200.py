"""Loopback-only controlled experiment. No address, settings file or real adapter."""
import argparse
import asyncio
from dataclasses import asdict
import json
import math
from pathlib import Path
from time import perf_counter

from app.commissioning.finite_position_site import MdhPositionModel
from app.control.docker_grasp_session import ArmSweepWorkspace
from app.digital_twin.docker_runtime import docker_settings, ensure_docker_idle, ensure_docker_speed
from app.robots.lebai_sdk_bridge import connect_docker_simulator_client
from candidates.docker_sweep import check, quiet, demand
from candidates.chase200 import SpatialChase, SLOT, FRESH

from candidates.chase_trials import Scenario, scenarios, input_at, profiles_for

CASES = dict(long=4., release=.70, turn=1.40, wide=4.2, mixed=4.0)
DIAGNOSTIC = dict(mixed=4., peak_release=.60)
PROFILES = ('arc60','arc200','adaptive')


def hand_input(case,t):
    if case in ('wide','peak_release'):
        return min(1.52,2.8*t),0.,0.
    if case in ('mixed','mixed_release'):
        a = min(1.,t/.54)
        b = min(1.,max(0.,(t-1.10)/.65))
        return 1.52*a, .035*a-.10*b, .030*a+.053*b
    return demand(case,t),0.,0.


async def read(client,*,observe_late=False):
    a = perf_counter()
    k = await client.get_kin_data()
    b = perf_counter()
    q, v, target = [k[key] for key in ('actual_joint_pose','actual_joint_speed','target_joint_pose')]
    p = tuple(k['actual_tcp_pose'][key] for key in ('x','y','z'))
    if (b-a >= (.25 if observe_late else FRESH) or any(len(j)!=6 for j in (q,v,target))
            or not all(map(math.isfinite,[*p,*q,*v,*target]))):
        raise ValueError('invalid_feedback')
    return a,b,q,target,v,p,k['target_joint_speed'][0]


async def wait_fresh_idle(client,row):
    if row.get("series") not in ("stride","ramp"):
        return await quiet(client)
    limit=perf_counter()+12.
    count=0
    while perf_counter()<limit:
        state=await client.get_robot_state()
        if state not in ("MOVING","IDLE"):
            raise ValueError("unexpected_state_"+str(state))
        a,b,q,_,v,p,_=await read(client,observe_late=True)
        if b-a>=FRESH:
            row.setdefault('discarded_idle_reads',[]).append(b-a)
        count=count+1 if b-a<FRESH and state=="IDLE" and max(map(abs,v))<.002 else 0
        if count>=3:
            return (a+b)/2,q,v,p
        await asyncio.sleep(.04)
    raise ValueError('unsettled')


async def exercise(client,row):
    settings = docker_settings(fixed_grasp_vr=True).lebai
    model = MdhPositionModel.from_settings(settings)
    ready = list(settings.teleop_ready_q)
    center,orientation = model.forward(ready)
    if row.get("series") in ("traverse","across","confirmation","coast","glide","finish","brake","cruise","sprint","link","near","stride","ramp"):
        trace = Scenario(**row["scenario"])
        if trace not in scenarios(row["series"]):
            raise ValueError("unknown_traverse")
        # Isolated simulator only. Rotate the start without rotating the
        # workspace or treating the shifted start as a new ready reference.
        ready[0] = trace.start_yaw
    initial,_ = model.forward(ready)
    await wait_fresh_idle(client,row)
    mid = await client.movej(list(ready),2.,1.,0.,0.)
    if type(mid) is not int or mid<=0:
        raise ValueError('prepare_result')
    await asyncio.sleep(.25)
    _,q,_,origin = await wait_fresh_idle(client,row)
    if (max(abs(x-y) for x,y in zip(q,ready,strict=True))>.002
            or math.dist(initial,origin)>.0005):
        raise ValueError('model_mismatch')
    w = ArmSweepWorkspace(center)
    if row.get('series') in ('link','near','stride','ramp'):
        from app.control.real_arm_sweep import SiteArmSweepWorkspace
        from candidates.field_glide import FieldPlanner
        from candidates.sweep_link import LinkedFieldPlanner,NearFieldPlanner
        w=SiteArmSweepWorkspace(center,0.,w.lower,w.upper)
        from candidates.sweep_stride import StridePlanner
        if row['series']=='ramp':
            from candidates.sweep_ramp import planner_class
            cls=planner_class(row['profile'])
            row['j1_cap']=.50 if row['profile']=='cap50' else .31
        else:
            cls={'field':FieldPlanner,'link':LinkedFieldPlanner,'near':NearFieldPlanner,'stride':StridePlanner}[row['profile']]
        plan=cls(settings,model,w,orientation,acceleration=9.)
        row['target_rate']=[]
    elif row['profile']=='sprint':
        from candidates.v11_brake import SprintChase
        plan=SprintChase(settings,model,w,orientation)
    elif row['profile']=='cruise':
        from candidates.v11_brake import CruiseChase
        plan=CruiseChase(settings,model,w,orientation)
    elif row['profile']=='brake':
        from candidates.v11_brake import BrakeChase
        plan=BrakeChase(settings,model,w,orientation)
    elif row['profile']=='finish':
        from candidates.v11_motion import ApproachChase
        plan = ApproachChase(settings,model,w,orientation)
    else:
        plan = SpatialChase(settings,model,w,orientation,profile=row['profile'])
    case = row['case']
    end = (CASES | DIAGNOSTIC | {'mixed_release':.60})[case]
    if 'scenario' in row:
        trace = Scenario(**row['scenario'])
        end = trace.end
        sample_hand = lambda t: input_at(trace,t)
    else:
        sample_hand = lambda t: hand_input(case,t)
    row.update(samples=[], writes=[], plans=[], decisions=[], release=end, radius=math.hypot(*center[:2]))
    last = None
    index = 0
    due = first = perf_counter()
    while True:
        stride_trial=row.get('series') in ('stride','ramp')
        a,b,q,prior,v,p,tv = await read(client,observe_late=stride_trial)
        if stride_trial and (b-a>=FRESH or b-due>=SLOT):
            # Do not feed stale state to the planner or backfill a missed slot.
            row.setdefault('late_reads',[]).append([a-first,b-first,b-due])
            if not row['samples'] or b-first-row['samples'][-1][0]>=.25:
                raise ValueError('feedback_gap')
            if b>=due:
                due=b+SLOT
            continue
        t = (a+b)/2-first
        if (not w.contains_feedback(p) or not -1.56<q[0]<1.56
                or math.dist(model.forward(q)[0],p)>.0005):
            raise ValueError('simulation_path_mismatch')
        row['samples'].append([t,q[0],v[0],*p])
        if 'target_rate' in row:
            row['target_rate'].append([t,tv])
        if b-first >= end:
            plan.release()
            break
        while index*.020 <= b-first:
            plan.observe(index*.020,p,sample_hand(index*.020))
            index += 1
        if b >= due:
            if b-due >= SLOT:
                raise ValueError('missed_slot')
            # Logical hand frames and feedback use the same relative clock.
            start = perf_counter()
            if 'target_rate' in row:
                result=plan.plan(start-first,a-first,q,prior,v,slot_time=b-first)
            else:
                result = plan.plan(b-first,a-first,q,prior,v)
            now = perf_counter()
            row['plans'].append([b-first,(now-start)*1000,asdict(result) if result else None])
            row['decisions'].append(dict(actual=q,prior=prior,rate=v,goal=plan.goal,
                                         reason=plan.reason,rebased=plan.last_rebase))
            if plan.staged:
                if row['profile'] in ('stride','ramp'):
                    row['decisions'][-1]['adjustment']=plan.adjustment
                row['decisions'][-1]['previous_used'] = plan.previous_used
                row['decisions'][-1]['feedback_start'] = a-first
                row['decisions'][-1]['stage_age'] = plan.history.age(b-first)
                row['decisions'][-1]['sustained'] = plan.history.sustained(
                    w.heading(plan.goal)-w.heading(p),math.hypot(*p[:2]))
            if result is not None:
                pt = model.forward(result.joints)[0]
                if last is None or math.dist(last,pt)>=.001:
                    entry = perf_counter()
                    if entry-first>=end:
                        plan.release()
                        break
                    if entry-a>=FRESH or entry-first-plan.latest>=FRESH:
                        if stride_trial:
                            # Simulate the live pre-write age gate: discard this
                            # slot before any SDK call. Never reuse its command.
                            row.setdefault('expired_slots',[]).append([b-first,entry-a,entry-first-plan.latest])
                            due=b+SLOT
                            await asyncio.sleep(.005)
                            continue
                        raise ValueError('expired_before_entry')
                    mid = await client.towardj(list(result.joints),9.,1.5,0.,0.)
                    if type(mid) is not int or mid<=0 or perf_counter()-entry >= 1.:
                        raise ValueError('motion_receipt')
                    row['writes'].append([entry-first,result.joints[0],sample_hand((index-1)*.020)[0],
                                          result.gap,mid,result.lead,result.distance])
                    if 'scenario' in row:
                        row.setdefault('hand_frames',[]).append(index-1)
                    last = pt
                    if row['profile']=='near':
                        plan.acknowledged_yaw=result.joints[0]
                    elif row['profile']=='stride':
                        plan.acknowledge(b-first,result.joints[0])
            due = b+SLOT
        await asyncio.sleep(min(.010,max(.001,due-perf_counter()-.005)))
    # Do not issue a target, stop or resume on simulated release.
    for _ in range(200):
        a,b,q,_,v,p,_ = await read(client)
        if not w.contains_feedback(p):
            raise ValueError('tail_outside')
        row['samples'].append([(a+b)/2-first,q[0],v[0],*p])
        if b-first >= end+1.2:
            break
        await asyncio.sleep(.013)
    _,q,_,p = await wait_fresh_idle(client,row)
    if not w.contains_feedback(p) or math.dist(row['samples'][-1][3:],p)>.001:
        raise ValueError('tail_unsettled')
    row['complete'] = True


async def run(args):
    identity = check(args.container)
    with args.output.open('x',encoding='utf8') as log:
        client = await connect_docker_simulator_client(isolated_test=True)
        if check(args.container)!=identity:
            raise ValueError('admission_changed')
        await ensure_docker_idle(client)
        await ensure_docker_speed(client)
        if any(abs(x)>1e-9 for x in (await client.get_tcp()).values()):
            raise ValueError('zero_tool_required')
        selected = DIAGNOSTIC if args.diagnostic else CASES
        cases = [(name,case) for case in selected for name in PROFILES
                 if not args.diagnostic or case!='mixed' or name=='adaptive']
        if args.responsive or args.pace:
            followup = ('turn','peak_release','mixed','wide','release','long')
            if args.pace:
                followup += ('mixed_release',)
            cases = [(name,case) for case in followup
                     for name in ('balanced','pace' if args.pace else 'responsive')]
        if args.axis:
            cases = [(name,case) for case in ('mixed','mixed_release')
                     for name in ('pace','axis')]
        if args.balanced:
            cases = [(name,'mixed') for name in ('adaptive','balanced')]
        if args.coupled:
            cases = [(name,'mixed') for name in ('adaptive','coupled')]
        jobs = [(name,case,None) for name,case in cases]
        if args.series:
            profiles = profiles_for(args.series)
            jobs = [(name,trace.case,trace) for trace in scenarios(args.series) for name in profiles]
        for n,sequence in enumerate((jobs, reversed(jobs)),1):
            for idx,(profile,case,trace) in enumerate(sequence):
                if args.series=='ramp' and (n-1)*len(jobs)+idx+1<args.ramp_from_run:
                    continue
                if args.stride_from_pair and (n-1)*len(jobs)//2+idx//2+1<args.stride_from_pair:
                    continue
                if args.link_final_pair and (n!=2 or case!='wide' or trace.sign!=1):
                    continue
                if check(args.container)!=identity:
                    raise ValueError('admission_changed')
                row = dict(round=n,profile=profile,case=case,rebase=True,
                           cap=.060 if profile=='arc60' else .200,
                           complete=False,image=identity['image_id'])
                if trace:
                    row.update(series=args.series,scenario=asdict(trace))
                try:
                    await asyncio.wait_for(exercise(client,row),timeout=30.)
                finally:
                    print(json.dumps(row,allow_nan=False),file=log,flush=True)
                print(n,profile,case,len(row['writes']),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container',required=True)
    parser.add_argument('--output',type=Path,required=True)
    subset = parser.add_mutually_exclusive_group()
    subset.add_argument('--series',choices=('phase','reserve','burst','stage','traverse','medium','across','confirmation','coast','glide','finish','brake','cruise','sprint','link','near','stride','ramp'))
    parser.add_argument('--ramp-from-run',type=int,default=1,choices=range(1,49),
                        help='Start an independent ramp experiment at a selected gesture')
    subset.add_argument('--axis',action='store_true')
    subset.add_argument('--pace',action='store_true')
    subset.add_argument('--responsive',action='store_true')
    subset.add_argument('--diagnostic',action='store_true')
    subset.add_argument('--balanced',action='store_true')
    subset.add_argument('--coupled',action='store_true')
    parser.add_argument('--run',action='store_true')
    parser.add_argument('--stride-from-pair',type=int,choices=range(1,17),
                        help='Start a separate trial from a full comparison pair (no automatic retries)')
    parser.add_argument('--link-final-pair',action='store_true',
                        help='Explicit separate second-pass +yaw long pair only, in reverse order')
    args = parser.parse_args()
    if args.ramp_from_run!=1 and args.series!='ramp':
        parser.error('--ramp-from-run requires --series ramp')
    if args.stride_from_pair and args.series!='stride':
        parser.error('--stride-from-pair requires --series stride')
    if args.link_final_pair and args.series!='link':
        parser.error('--link-final-pair requires --series link')
    if args.run:
        asyncio.run(run(args))
    else:
        print('Preview only, 2 passes on the dedicated local simulator.')
