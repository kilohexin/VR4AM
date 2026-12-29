"""B-profile fixed Grip trial. Pinned local simulator only, no service/real fallback."""
import argparse
import asyncio
import json
import math
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace as NS

from app.commissioning.finite_position_site import MdhPositionModel
from app.commissioning.qpc_event_loop import new_qpc_loop
from app.control.docker_grasp_session import ArmSweepWorkspace
from app.control.finite_position_types import PositionIntent
from app.control.real_arm_sweep import SiteArmSweepWorkspace
from app.digital_twin.docker_runtime import docker_settings, ensure_docker_idle, ensure_docker_speed
from app.robots.lebai_codec import estop_fault
from app.robots.lebai_sdk_bridge import connect_docker_simulator_client
from candidates.docker_sweep import check, quiet
from candidates.fixed_grip import GripOwner, FixedPlanner, Stable


def planner(planner_type=FixedPlanner):
    settings = docker_settings(fixed_grasp_vr=True).lebai
    ready = list(settings.teleop_ready_q)
    model = MdhPositionModel.from_settings(settings)
    center, orientation = model.forward(ready)
    sector = ArmSweepWorkspace(center)
    w = SiteArmSweepWorkspace(center,0.,sector.lower,sector.upper)
    return planner_type(settings,model,w,orientation,acceleration=9.), ready


def frame(seq, ms, hand, client_ms):
    stamp=round(ms*1e6)
    item=PositionIntent('xr-finite-offline',1,seq,stamp,'held',(0.,)*3,sweep=hand)
    beat=NS(received_ns=stamp,frame=NS(seq=seq,client_mono_ms=client_ms,
        tracking_valid=True,visibility='visible',right=NS(grip=False,trigger=0.)))
    return item,beat


def waveform(case,t):
    if case=='short':
        return min(.42,t*2.45)
    if case=='reverse':
        return min(t,.70)*1.65 - min(.65,max(0,t-.70))*2.2
    if case=='regrip':
        return -min(.22,t*.8)
    if case=='mixed':
        return min(.32,t*.8)
    return min(t*2.45,1.40)


async def trial(client,row,owner,planner_type=FixedPlanner):
    case=row['case']
    plan,ready=planner(planner_type)
    _,q,_,p=await quiet(client)
    if case!='regrip':
        mid=await client.movej(ready,2.,1.,0.,0.)
        if type(mid) is not int or mid<=0:
            raise ValueError('ready_unknown')
        await asyncio.sleep(.25)
        _,q,_,p=await quiet(client)
        if max(abs(x-y) for x,y in zip(ready,q))>.002:
            raise ValueError('not_ready')
    if math.dist(plan.model.forward(q)[0],p)>.0005:
        raise ValueError('model_mismatch')
    control=owner.begin(plan,*frame(0,0,(0.,)*3,0),p)
    end={'hold':3.5,'gap':3.5,'reverse':3.5,'early':.56,'late':.76,'regrip':1.5,'mixed':3.5,'short':1.8}[case]
    row.update(samples=[],writes=[],stops=[],initial=q[0],complete=False)
    first=perf_counter()
    clock=lambda:perf_counter()-first
    last_id=None
    async def write(proposal):
        nonlocal last_id
        goal=plan.w.heading(plan.goal)
        entry=clock()
        last_id=await client.towardj(list(proposal.joints),9.,1.5,0.,0.)
        row['writes'].append([entry,clock(),proposal.joints[0],proposal.distance,last_id])
        row.setdefault('goals',[]).append(goal)
        return last_id

    async def stop():
        row['stops'].append(clock())
        await client.stop_move()
        row['ack']=clock()
        # Fault injection is only on delivery to the supervisor, after the
        # actual native result. Never count it as measured SDK latency.
        if case=='mixed':
            await asyncio.sleep(1.12)
        row['delivery']=clock()

    async def feedback(*, settling=False):
        a=clock()
        k=await client.get_kin_data()
        b=clock()
        actual=k['actual_joint_pose']
        v=k['actual_joint_speed']
        p=tuple(k['actual_tcp_pose'][x] for x in ('x','y','z'))
        if not plan.w.contains_feedback(p):
            raise ValueError('feedback_outside_workspace')
        if math.dist(plan.model.forward(actual)[0],p)>.0005:
            raise ValueError('feedback_model_mismatch')
        if not settling and b-a>=.1:
            row.setdefault('discarded',[]).append((a,b))
            if not row['samples'] or b-first-row['samples'][-1][0]>=.25:
                raise ValueError('feedback_gap')
            return None
        row['samples'].append([(a+b)/2,actual[0],v[0],*p])
        return a,actual,k['target_joint_pose'],v,p,k['target_joint_speed']

    async def verify():
        stable=Stable()
        while True:
            data,state,running,estop=await asyncio.gather(
                feedback(settling=True),client.get_robot_state(),
                client.get_running_motion(),client.get_estop_reason())
            stamp,q,_,v,p,tv=data
            motion=await client.get_motion_state(running) if running else None
            age=clock()-stamp
            row.setdefault('rest',[]).append([stamp,age,state,running,motion,estop])
            if estop_fault(estop) or state not in ('IDLE','MOVING'):
                raise ValueError(('stop_state',state,estop))
            if running not in (None,0,last_id):
                raise ValueError(('foreign_motion',running,last_id))
            if age>=.1:
                stable=Stable()
                continue
            idle=state=='IDLE' and (not running or motion=='FINISHED')
            if stable.add(stamp,idle,q,v,tv,p):
                row['verified']=clock()
                return
            await asyncio.sleep(.025)

    waiter=None
    def up():
        nonlocal waiter
        if waiter is None:
            row['release']=clock()
            waiter=control.release(stop,verify)
        return waiter

    def release_seen():
        if clock()<end:
            return False
        row['blocked_at_entry']=True
        up()
        return True

    timer=asyncio.get_running_loop().call_later(end,up)
    i=seq=1
    try:
        while not control.closed:
            data=await feedback()
            if data is None:
                continue
            a,q,prior,v,p,_=data
            if control.closed or clock()>=end:
                break
            while i*.020<=clock():
                t=i*.020
                i+=1
                # Delayed delivery with continuous frame IDs and a catch-up pair.
                if case=='gap' and .40<=t<.50:
                    continue
                client_ms=t*1000
                if case=='gap' and .50<=t<.60:
                    client_ms-=max(0,80-(t-.50)*800)
                sweep=(waveform(case,t),0.,0.)
                if case=='mixed':
                    u=min(1.,t/.4)
                    sweep=(sweep[0],-.022*u,.018*u)
                control.input(*frame(seq,t*1000,sweep,client_ms),p)
                seq+=1
            if clock()>=end:
                break
            await control.dispatch(a,q,prior,v,clock,write,
                released=release_seen if row.get('mode')=='turn' else None)
            if control.closed:
                break
            await asyncio.sleep(min(.008,max(.001,control.last_write+.095-clock())))
    finally:
        timer.cancel()
        task=up()
        await task
    row['recovered']=control.after>0
    row['late']=control.stop.late
    if (not control.stop.ready or len(row['stops'])!=1 or not row['writes']
            or (case=='mixed' and not row['late'])
            or any(w[0]>=row['release'] for w in row['writes'])
            or (case=='gap' and (not row['recovered'] or
                any(.48<=w[0]<.52 for w in row['writes'])))):
        raise RuntimeError('release_or_gap')
    row['complete']=True


def summary(row):
    samples=row['samples']
    up=row['release']
    before=max((x for x in samples if x[0]<=up),key=lambda x:x[0])
    end=samples[-1]
    peak=max(abs(x[2])*math.hypot(*x[3:5]) for x in samples)
    distance=math.dist(before[3:],end[3:])
    error=abs(end[1]-row['initial']-waveform(row['case'],up))
    if row['case']=='mixed':
        w,_=planner()
        goal=w.w.advance(samples[0][3:],(0.,)*3,(.32,-.022,.018))
        error_mm=math.dist(goal,end[3:])*1000
        row['mixed_error_mm']=error_mm
        if error_mm>3.:
            raise RuntimeError(('mixed_endpoint_error_mm',error_mm))
    if row['case'] in ('hold','gap','reverse','regrip','short') and error>.01:
        raise RuntimeError(('endpoint_error',error))
    turn=None
    if row['case']=='reverse':
        turn=next(x[0]-.70 for x in samples if x[0]>.70 and x[2]<-.02)
    return dict(case=row['case'],writes=len(row['writes']),peak_mm_s=round(1000*peak),
        max_lead_mm=round(max(w[3] for w in row['writes'])*1000,1),
        release_speed=round(1000*abs(before[2])*math.hypot(*before[3:5])),
        sample_before_ms=round((up-before[0])*1000),residual_mm=round(distance*1000,1),
        ack_ms=round(1000*(row['ack']-row['stops'][0])),
        verified_ms=round((row['verified']-up)*1000),error_deg=round(math.degrees(error),2),
        reverse_ms=None if turn is None else round(turn*1000))


async def main(args):
    ident=check(args.container)
    with args.output.open('x',encoding='utf8') as log:
        client=await connect_docker_simulator_client(isolated_test=True)
        if check(args.container)!=ident:
            raise ValueError('admission_changed')
        await ensure_docker_idle(client)
        await ensure_docker_speed(client)
        if any(abs(x)>1e-9 for x in (await client.get_tcp()).values()):
            raise ValueError('requires_virtual_zero_tool')
        owner=GripOwner()
        for n in range(2):
            for name in ('hold','gap','reverse','early','late','mixed','regrip'):
                if check(args.container)!=ident:
                    raise ValueError('admission_changed')
                row=dict(case=name,round=n+1)
                try:
                    await asyncio.wait_for(trial(client,row,owner),timeout=24.)
                    print(n+1,summary(row),flush=True)
                finally:
                    print(json.dumps(row,allow_nan=False),file=log,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container',required=True)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--run',action='store_true')
    args=parser.parse_args()
    if args.run:
        with asyncio.Runner(loop_factory=new_qpc_loop) as runner:
            runner.run(main(args))
    else:
        print('Preview only. Two isolated simulator passes, B, yaw and release.')
