"""Replay recorded slots locally through the isolated candidate. Never run a motion worker."""
import argparse
from collections import Counter
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from contextlib import redirect_stdout
from io import StringIO
from time import perf_counter, thread_time
from hashlib import sha256


def deny(event,args):
    if event in ('socket.connect','socket.bind','socket.getaddrinfo','socket.sendto') or (
            event=='import' and args[0].split('.')[0]=='lebai_sdk'):
        raise AssertionError("offline_only")


def continuous_prefixes(hands, lease_ns):
    """No XR pairing evidence in this replay. Reject the tail until a new Grip zero."""
    last=None
    blocked=False
    for row in hands:
        if row['event']=='release' or row.get('relative_sweep') is None:
            last=None
            blocked=False
        elif last is None:
            blocked=any(row['relative_sweep'])
            last=row
        else:
            if (row['generation']!=last['generation'] or row['input_seq']!=last['input_seq']+1
                    or not 0<=row['received_ns']-last['received_ns']<lease_ns):
                blocked=True
            last=row
        if not blocked:
            yield row


def replay(package,admission,trace,*,profile=False,probe_gaps=False,extra_ms=0,continuity=False,
           carry_targets=False,prefixes_only=False):
    root=Path(__file__).resolve().parents[1]
    sys.path[:0]=[str(package/'backend'),str(package),str(root/'backend')]
    from scripts.check_ar60_release import check,manifest_for,release_id
    from scripts import run_v11_field
    from app.v11 import field_session
    FieldGlideSession=getattr(field_session,'DirectFieldSession',field_session.FieldGlideSession)
    from app.v11.field_glide import FieldPlanner
    from app.control.finite_position_types import PositionIntent
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.schemas.messages import Pose
    def feedback(k):
        return NS(actual_q=tuple(k['actual_q']),target_q=tuple(k['target_q']),
                  actual_tcp=Pose(**k['actual_tcp']),captured_ns=k['snapshot_read_started_ns'],
                  actual_qd=tuple(k['actual_qd']),target_qd=tuple(k['target_qd']))
    from tests.control.test_ar60 import rig
    def calculate(session,w,aim,sample,slot):
        if hasattr(session,'next_command_at_slot'):
            return session.next_command_at_slot(w,aim,None,sample,slot)
        return session.next_command(w,aim,None,sample)
    if check(package,True)[1]:
        raise ValueError('package_changed')
    archive=json.loads(admission.read_text(encoding='utf8'))
    paths={Path(k).name:Path(k) for k in archive['input_hashes']}
    for path in paths.values():
        local=path.resolve()
        if not local.is_relative_to(root.parent) or local.name not in (
                'offline-front50-control.yaml','operator-selected-ready-pose.json',
                'result.json','admission.json','default.yaml'):
            raise ValueError('nonlocal_reference')
        if sha256(local.read_bytes()).hexdigest()!=archive['input_hashes'][str(path)]:
            raise ValueError('reference_changed')
    output=StringIO()
    with redirect_stdout(output):
        run_v11_field.main(['--config',str(paths['offline-front50-control.yaml']),
            '--ready-pose',str(paths['operator-selected-ready-pose.json']),
            '--reference-survey',str(paths['result.json']),'--output',str(package/'.tmp'/'nonexecuting-preview')])
    report=json.loads(output.getvalue())
    if (report['v11_survey_current'] or report['ar60_release_id']!=release_id(manifest_for(package))
            or report['side_lead_mm']!=200 or report['plan_period_ms']!=100
            or report['lead_profile']!=FieldGlideSession.lead_profile
            or (hasattr(FieldGlideSession,'planner_class') and
                report['extended_j1_limit_rad']!=FieldGlideSession.planner_class.j1_limit_rad)):
        raise ValueError('invalid_offline_preview')
    binding=archive['settings_binding']
    previous,_,_,_,_=rig()
    adapter=previous.adapter  # test fixture rejects any attempt to construct an SDK client
    adapter.settings=replace(adapter.settings,expected_tcp=replace(adapter.settings.expected_tcp,**binding['expected_tcp']),
        joint_limit_margin_rad=binding['joint_limit_margin_rad'],
        **{k:tuple(binding[k]) for k in ('soft_joint_min_rad','soft_joint_max_rad','teleop_ready_q',
                                         'startup_tcp_min_m','startup_tcp_max_m')})
    adapter.position_model=MdhPositionModel.from_settings(adapter.settings)
    if adapter.position_model.model_sha256!=archive['model_sha256']:
        raise ValueError('mismatched_model')
    slots={}
    snapshots={}
    hands=[]
    with trace.open(encoding='utf8') as src:
        for line in src:
            row=json.loads(line)
            if row['kind']=='real_sweep_towardj_target' and not row.get('tool_spin'):
                slots[row['generation'],row['input_seq']]=row
            if row['kind']=='robot_kinematics':
                snapshots[row['snapshot_read_started_ns']]=row
            if row['kind']=='finite_position_input':
                hands.append(row)
    at=0
    stats=Counter()
    if prefixes_only:
        from app.control.finite_position_types import INPUT_NS
        hands=list(continuous_prefixes(hands,INPUT_NS))
        retained={(f['generation'],f['input_seq']) for f in hands if f['event']=='held'}
        stats['recorded_slots']=len(slots)
        slots={k:v for k,v in slots.items() if k in retained}
        stats['excluded_unpaired_slots']=stats['recorded_slots']-len(slots)
    probes={}
    precursors=set()
    outcomes=[]
    if probe_gaps:
        from copy import copy,deepcopy
        sent=list(slots.values())
        for i,(before,after) in enumerate(zip(sent,sent[1:]),2):
            if not (before['lead_kind']==after['lead_kind']=='glide'
                    and before['generation']==after['generation']
                    and after['started_ns']-before['started_ns']>200_000_000):
                continue
            due=before['plan_started_ns']+100_000_000
            between=[k for t,k in snapshots.items() if before['started_ns']<t<after['sample_ns']
                     and k['snapshot_read_purpose']=='position_progress' and k['snapshot_read_completed_ns']<=due]
            if len(between)!=1:
                continue
            held=[f for f in hands if f['generation']==before['generation'] and before['input_ns']<f['received_ns']<=due]
            if held and all(f['event']=='held' for f in held):
                probes[before['generation'],held[-1]['input_seq']]=(i,before,after,due,feedback(between[0]))
                precursors.add((before['generation'],before['input_seq']))
    timings=[]
    fingerprint=sha256()
    if profile:
        import cProfile
        import pstats
        profiler=cProfile.Profile()
    peak=0.
    beat=lambda:NS(received_ns=at,frame=NS(session_id='quest-replay',visibility='visible',tracking_valid=True))
    # Separate synthetic test. Never substitute invented speed for an observed sample.
    for sign in (-1,1):
        sim=FieldGlideSession(adapter,NS(generation=1),heartbeat=beat,
            authorize=lambda:None,recorder=None,clock=lambda:at)
        sim.sweep_acceleration=9.
        w=sim.workspaces['side']
        q=adapter.settings.teleop_ready_q
        p,o=adapter.position_model.forward(q)
        r=math.hypot(*p[:2])
        measured=Pose(p=(*p[:2],p[2]+.00002),q=o)
        sample=NS(actual_q=q,target_q=(q[0]+.02*sign,*q[1:5],q[5]+.001),
            actual_tcp=measured,actual_qd=(sign*.46/r,0.,0.,0.,0.,0.))
        for i in range(37):
            at+=20_000_000
            sweep=sign*(min(31,i)*.044-max(0,i-31)*.035)
            sim.offer(PositionIntent('xr-finite-synthetic',1,i,at,'held',(0.,)*3,sweep=(sweep,0.,0.)))
            if i in (5,10,15,20,25,31,36):
                sample.captured_ns=at-10_000_000
                aim=sim.sweep_aim(w,sample,p,p)
                cmd=sim.next_command(w,aim,None,sample)
                if i not in (31,36):
                    continue
                if not cmd:
                    raise ValueError(('synthetic_command_missing',i,sim._glide.reason))
                arc=sign*(cmd[1][0]-q[0])*r
                if i==31:
                    if not .19999<=arc<=.200001:
                        raise ValueError('missing_full_arc')
                    last_target=cmd[0].p
                elif getattr(sim,'fixed_origin',False):
                    if not 0<=arc<=.200001 or not sim._glide.endpoint.retreating:
                        raise ValueError('failed_direct_turn')
                elif not (-.018001<=arc<0 and sim._sweep_target_changed(
                        cmd[0].p,last_target,aim,last_target,allow_fine=True)):
                    raise ValueError('failed_reverse')
        sim.offer(PositionIntent('xr-finite-synthetic',1,37,at,'release',(0.,)*3))
        if sim.next_command(w,aim,None,sample) is not None:
            raise ValueError('goal_after_release')
        stats['synthetic_accelerate_reverse_release']+=1
    attempts=Counter()
    checked=FieldPlanner._path
    def count_checks(planner,*args):
        attempts[stats['slots']]+=1
        return checked(planner,*args)
    s=last=last_intent=None
    continuity_rows=[]
    for f in hands:
        at=f['received_ns']
        if f['event']=='release' or f.get('relative_sweep') is None:
            s=last=last_intent=None
            continue
        if s is None:
            s=FieldGlideSession(adapter,NS(generation=f['generation']),heartbeat=beat,
                authorize=lambda:None,recorder=None,clock=lambda:at)
            w=s.workspaces['side']
        s.offer(PositionIntent('xr-finite-replay',f['generation'],f['input_seq'],at,'held',(0.,)*3,
                              sweep=tuple(f['relative_sweep'])))
        key=(f['generation'],f['input_seq'])
        if key in probes:
            # Missing frames have no inner start timestamp. Branch from the
            # previous plan, without changing the subsequent historical replay.
            i,before,after,due,mid=probes[key]
            original_at=at
            try:
                at=due+500_000
                shadow=copy(s)
                shadow._glide=deepcopy(s._glide)
                shadow._frames=s._frames.copy()
                shadow._cross=s._cross.copy()
                shadow.history=s.history.copy()
                goal=shadow.sweep_aim(w,mid,before['desired_p'],last)
                if not shadow._arc:
                    raise ValueError('probe_left_arc')
                proposal=calculate(shadow,w,goal,mid,at)
                outcomes.append(dict(next_slot=i,seq=f['input_seq'],prior_extra_ms=extra_ms,
                    block=after['blocks_after_previous_target'],reason=shadow._glide.reason,
                    delta_mm=round(math.dist(proposal[0].p,last)*1000,3) if proposal else None))
            finally:
                at=original_at
        event=slots.get(key)
        if not event:
            continue
        if event['input_ns']!=at or event['grasp_pose']!='side':
            raise ValueError('mismatched_input')
        at=event['plan_started_ns']
        stats['slots']+=1
        k=snapshots[event['sample_ns']]
        sample=NS(actual_q=tuple(k['actual_q']),target_q=tuple(k['target_q']),
                  actual_tcp=Pose(**k['actual_tcp']),captured_ns=event['sample_ns'],
                  actual_qd=tuple(k['actual_qd']),target_qd=tuple(k['target_qd']))
        s.sweep_acceleration=event['requested_joint_acceleration_radps2']
        p=sample.actual_tcp.p
        prior=last or p
        sample.motion_state=k.get('motion_state')
        sample.running_motion=k.get('running_motion')
        aim=s.sweep_aim(w,sample,event['desired_p'],prior)
        last=event['target_p']
        if continuity:
            # Keep the original measured feedback on every slot. Optionally
            # feed back the last accepted proposal to test consecutive skips.
            # Neither mode predicts a different physical trajectory.
            desired=event['desired_p']
            prior_intent=last_intent or p
            lead=s.tracking_lead(w,aim,p)
            first=w.next_target(aim,p,lead)
            def changed(point):
                return s._sweep_target_changed(point,prior,desired,prior_intent,allow_fine=True)
            accepted=changed(first)
            result=calculate(s,w,aim,sample,at) if accepted else None
            dispatched=bool(result and changed(result[0].p))
            def arc_mm(point):
                return round((w.heading(point)-w.heading(p))*math.hypot(*p[:2])*1000,2)
            if dispatched and (math.dist(result[0].p,p)>lead+1e-8 or not w.contains_feedback(result[0].p)
                    or abs(result[1][0]-sample.actual_q[0])>.500001):
                raise ValueError('continuity_invalid_target')
            decision='dispatch' if dispatched else ('skipped' if result or not accepted else 'no_solution')
            stats[decision]+=1
            if carry_targets:
                last=result[0].p if dispatched else prior
            if dispatched or not carry_targets:
                last_intent=desired
            continuity_rows.append(dict(motion=event['motion_id'],mode=s.aim_kind,
                previous=arc_mm(prior),original=arc_mm(event['target_p']),requested=arc_mm(desired),
                candidate=arc_mm(result[0].p) if dispatched else None,decision=decision,
                soft_brake=getattr(s,'_slow_turn',None) is not None))
            continue
        if not s._arc:
            continue
        stats['yaw_slots']+=1
        radius=math.hypot(*p[:2])
        turn=w.heading(aim)-w.heading(p)
        closing=math.copysign(radius,turn)*sample.actual_qd[0]
        if abs(turn)*radius>.5:
            stats['large']+=1
            if s._glide.history.sustained(turn,radius):
                stats['sustained']+=1
                if closing>.30:
                    stats['fast']+=1
            if closing>.30:
                stats['closing_above_300']+=1
        if key in precursors:
            at+=extra_ms*1_000_000
        s._glide._path=count_checks.__get__(s._glide)
        if profile: profiler.enable()
        cpu=thread_time()
        started=perf_counter()
        cmd=calculate(s,w,aim,sample,event['plan_started_ns'])
        elapsed=1000*(perf_counter()-started)
        spent=1000*(thread_time()-cpu)
        if profile: profiler.disable()
        del s._glide._path
        timings.append((elapsed,spent,stats['slots'],(at-event['sample_ns'])/1e6))
        fingerprint.update(json.dumps([stats['slots'],cmd[1] if cmd else None]).encode())
        if not cmd:
            stats['no_arc_solution']+=1
            continue
        pose,q=cmd
        if q[1:]!=sample.actual_q[1:] or not w.contains_feedback(pose.p):
            raise ValueError(('invalid_arc',stats['slots'], max(abs(a-b) for a,b in zip(q[1:],sample.actual_q[1:])), w.contains_feedback(pose.p)))
        arc=abs(q[0]-sample.actual_q[0])*math.hypot(*p[:2])
        if arc>.200001:
            raise ValueError('arc_oversize')
        peak=max(arc,peak)
        stats['arc_over_60']+=int(arc>.060001)
        stats['arc_over_160']+=int(arc>.160001)
        stats['arc_at_200']+=int(arc>=.199999)
    if stats['slots']!=len(slots) or not slots:
        raise ValueError('missing_slot')
    if continuity:
        return dict(stats,rows=continuity_rows,carry_targets=carry_targets,sdk_loaded='lebai_sdk' in sys.modules)
    if profile:
        pstats.Stats(profiler).strip_dirs().sort_stats('cumulative').print_stats(24)
    def pct(i):
        return round(sorted(timings)[math.ceil(i*len(timings))-1][0],2)
    return dict(stats,probes=outcomes,peak_arc_mm=round(peak*1000,2),sdk_loaded='lebai_sdk' in sys.modules,
                path_p50_ms=pct(.5),path_p95_ms=pct(.95),path_max_ms=pct(1),
                path_ge100=sum(t>=100 for t,*_ in timings),
                age_plus_path_ge100=sum(t+age>=100 for t,_,_,age in timings),
                planner_cpu_ms=round(sum(t[1] for t in timings),2),
                planner_wall_ms=round(sum(t[0] for t in timings),2),
                attempts_counts={n:len(rows) for n,rows in groups(timings,attempts)},
                attempts_median_ms={n:round(rows[len(rows)//2],2) for n,rows in groups(timings,attempts)},
                slowest_slot_wall_cpu_age_checks=[[i,round(t,2),round(c,2),round(age,2),attempts[i]]
                    for t,c,i,age in sorted(timings,reverse=True)[:5]],
                commands_sha256=fingerprint.hexdigest(),old_survey_current=report['v11_survey_current'])


def groups(timings,attempts):
    for n in sorted(set(attempts.values())):
        yield n,sorted(t for t,_,i,_ in timings if attempts[i]==n)


if __name__=='__main__':
    sys.addaudithook(deny)
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',action='store_true')
    parser.add_argument('--probe-gaps',action='store_true')
    parser.add_argument('--continuity',action='store_true')
    parser.add_argument('--carry-targets',action='store_true')
    parser.add_argument('--prefixes-only',action='store_true',
                        help='exclude slots from first missing or stale input until the next Grip')
    parser.add_argument('--extra-ms',type=int,choices=(0,2),default=0)
    for name in ('package','admission','trace'):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    print(json.dumps(replay(args.package.resolve(),args.admission,args.trace,
                            profile=args.profile,probe_gaps=args.probe_gaps,extra_ms=args.extra_ms,
                            continuity=args.continuity or args.carry_targets,carry_targets=args.carry_targets,
                            prefixes_only=args.prefixes_only)))
