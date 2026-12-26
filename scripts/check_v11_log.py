"""Audit an isolated V1.1 XR run without loading the SDK or any robot config."""
from pathlib import Path
import argparse
import json
import math
import statistics


def require(test,label):
    if not test:
        raise ValueError(label)


def audit(events):
    def kind(name):
        return [r for r in events if r['kind']==name]
    goals=kind('docker_grasp_target')
    inputs=kind('finite_position_input')
    reads=[r for r in kind('robot_kinematics') if r['snapshot_read_purpose']=='position_progress']
    stops=kind('stop_diagnostics')
    require(all(kind(name) for name in ('robot_state_sample','stop_diagnostics','docker_grasp_target')),
            'missing_records')
    require(all(r['state']['backend']=='LEBAI_DOCKER' for r in kind('robot_state_sample')),'not_simulated')
    require(all(r.get('motion_id') and not r.get('diagnostics_dropped_total') for r in goals),'missing_reply')
    require(all(r['outcome']=='confirmed' for r in stops)
            and {'disconnect','shutdown'}<={r['reason'] for r in stops},'unverified_exit')
    refresh=[r for r in stops if r.get('verification_mode')=='fresh_idle_only']
    require(refresh and all(not r['rpc_calls'] and len(r['samples'])>=2 and
            r['samples'][-1]['captured_ns']-r['samples'][0]['captured_ns']>=300_000_000
            for r in refresh),'incomplete_refresh')
    for row in goals:
        # Server receives the release asynchronously. Compare at native entry, not return.
        current=max((x for x in inputs if x['generation']==row['generation']
                     and x['received_ns']<=row['started_ns']),key=lambda x:x['input_seq'])
        require(current['event']=='held' and current.get('relative_sweep') is not None,'write_after_release')
    releases=[d['received_ns'] for d in inputs if d['event']=='release']
    require(len(releases)>=2,'missing_turn')
    start,end=releases[-2:]
    yaw=[r for r in inputs if start<r['received_ns']<end and r.get('relative_sweep') is not None]
    turn=min(yaw,key=lambda r:r['relative_sweep'][0])['received_ns']
    old=[r for r in goals if start<r['started_ns']<turn][-1]
    updated=[r for r in goals if turn<=r['started_ns']<end]
    require(updated and all(a['requested_joint_target_rad'][0]<=b['requested_joint_target_rad'][0]+1e-6
        for a,b in zip([old]+updated,updated)),'turn_target_reversed')
    arm=[r for r in reads if turn<=r['server_mono_ns']<end]
    bottom=min(arm,key=lambda r:r['actual_q'][0])
    near=min(reads,key=lambda r:abs(r['server_mono_ns']-end))
    require(abs(near['server_mono_ns']-end)<100_000_000,'no_release_sample')
    rest=next(r for r in kind('robot_state_sample') if r['server_mono_ns']>end
              and r['state']['robot_state']=='IDLE' and r['state']['finite_position']['phase']=='ready')
    require(rest['server_mono_ns']-end<5_000_000_000,'no_rest_before_reprepare')
    runs=[]
    for left,right in zip([0]+releases,releases):
        group=[r for r in goals if left<r['started_ns']<right]
        if len(group)<2:
            continue
        actual=[r for r in reads if group[0]['started_ns']<=r['server_mono_ns']<=right]
        dt=[(b['started_ns']-a['started_ns'])/1e6 for a,b in zip(group,group[1:])]
        runs.append(dict(count=len(group),median_ms=round(statistics.median(dt),2),
                         peak_yaw_mm_s=round(max((abs(r['actual_qd'][0])*math.hypot(
                             *r['actual_tcp']['p'][:2])*1000 for r in actual),default=0),1)))
    return dict(towardj=len(goals),gestures=runs,stop_checks=len(stops),fresh_refresh=len(refresh),
                claw_targets=[r['value'] for r in kind('parallel_virtual_claw')],
                turn_to_new_command_ms=round((updated[0]['started_ns']-turn)/1e6,1),
                turn_to_furthest_sample_ms=round((bottom['server_mono_ns']-turn)/1e6,1),
                release_sample_offset_ms=round((near['server_mono_ns']-end)/1e6,1),
                end_displacement_mm=round(math.dist(near['actual_tcp']['p'],rest['state']['actual_tcp']['p'])*1000,1))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description='Check the extended V1.1 deterministic gesture sequence')
    parser.add_argument('run')
    name=parser.parse_args().run
    require(Path(name).name==name and name not in ('','.','..'),'invalid_run')
    log=Path(__file__).resolve().parents[1]/'.tmp/v11/logs/commissioning'/name/'session.jsonl'
    with log.open(encoding='utf-8') as f:
        print(json.dumps(audit([json.loads(line) for line in f])))
