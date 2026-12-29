"""Offline replay against an assembled V1.1 package with an injected client only."""
from dataclasses import replace
import json
import os
from pathlib import Path
import runpy

import pytest
from app.control import robot_control as rc
from app.robots.base import BackendCommandError, StopReason
from app.recording.noop import NoopRecorder
from tests.control.test_robot_control import frame
from tests.robots.test_finite_position_web import profile
from app.robots.finite_position_web import RealFinitePositionAdapter

assert Path(rc.__file__).resolve().is_relative_to(Path(os.environ['FIELD_TEST_PACKAGE']))
pytestmark=pytest.mark.asyncio


@pytest.fixture(scope='module')
def archive():
    if not os.getenv('FIELD_RECOVERY'):
        pytest.skip('requires the archived field session')
    d=Path(os.environ['FIELD_RECOVERY'])
    report=json.loads((d/'ar/web-result.json').read_bytes())
    assert report['snapshot_unknown']==['get_motion_state']
    log=Path(report['log_session_dir'])/'session.jsonl'
    assert log.parent.name=='20261224T054021Z-c424cb04'
    with log.open(encoding='utf-8-sig') as src:
        events=[json.loads(line) for line in src]
    return json.loads((d/'ar-preview.json').read_bytes()),events


@pytest.mark.parametrize('purpose',['stop_completion','stop_verification'])
@pytest.mark.parametrize('delay',[.235,1.1])
async def test_archived_timeout(archive,purpose,delay):
    import asyncio
    _,events=archive
    rpc=next(e['calls']['get_motion_state'] for e in events if e['kind']=='snapshot_rpc_ownership')
    assert rpc['outcome']=='timeout' and rpc['remote_result_unknown']
    assert next(e for e in events if e['kind']=='snapshot_read_failed')['read_purpose']=='stop_completion'
    left=round(1e9*rpc['timeout_s'])
    assert left==160372300
    _,a,c,clock=await rig()
    calls=[]
    original=a._read_snapshot_input_fields
    async def fields(client,latencies,deadline_ns,**kwargs):
        result=await original(client,latencies,deadline_ns,**kwargs)
        clock.value=deadline_ns-left
        return result
    async def read(i):
        calls.append(i)
        await asyncio.sleep(delay)
        clock.advance_ms(delay*1000)
        return 'FINISHED'
    c.get_motion_state=read
    c.running_motion=71
    a._read_snapshot_input_fields=fields
    try:
        if delay>1:
            with pytest.raises(BackendCommandError,match='sdk_timeout:get_motion_state'):
                await a._read_snapshot(read_purpose=purpose)
            assert 'get_motion_state' in a._snapshot_calls.unknown_methods
            assert calls==[71] and not c.write_calls
            return
        snap=await a._read_snapshot(read_purpose=purpose)
        assert snap.running_motion is None and snap.motion_state=='FINISHED'
        assert clock.now_ns()-snap.captured_ns>=370000000
        assert calls==[71] and not c.write_calls and not a._snapshot_calls.unknown_methods
    finally:
        await a.disconnect()


@pytest.mark.parametrize('confirmed',[True,False])
async def test_archived_regrip(archive,confirmed):
    import math
    from types import SimpleNamespace as NS
    from app.v11.field_session import DirectFieldSession as FieldGlideSession
    from app.control.finite_position_types import PositionIntent
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.robots.lebai_codec import pose_from_lebai
    from app.schemas.messages import Pose,BackendState
    from app.robots.finite_position_plan import angle
    meta,events=archive
    rejected=next(e for e in events if e['kind']=='sweep_recovery_rejected')
    assert rejected['reason']=='grasp_recovery_pose_unverified' and rejected['after_confirmed_stop']
    sample=next(e for e in reversed(events) if e['kind']=='robot_kinematics'
                and e['server_mono_ns']<=rejected['server_mono_ns'])
    control,a,c,clock=await rig()
    try:
        b=meta['settings_binding']
        a.settings=replace(a.settings,expected_tcp=replace(a.settings.expected_tcp,**b['expected_tcp']),
            joint_limit_margin_rad=b['joint_limit_margin_rad'],
            **{k:tuple(b[k]) for k in ('soft_joint_min_rad','soft_joint_max_rad','teleop_ready_q',
                                         'startup_tcp_min_m','startup_tcp_max_m')})
        a.position_model=MdhPositionModel.from_settings(a.settings)
        assert a.position_model.model_sha256==meta['model_sha256']
        clock.value=rejected['server_mono_ns']
        snap=replace(a._snapshot,robot_state=BackendState(sample['robot_state']),
            captured_ns=sample['snapshot_read_started_ns'],tcp_setting=pose_from_lebai(b['expected_tcp']),
            actual_tcp=Pose(**sample['actual_tcp']),target_tcp=Pose(**sample['target_tcp']),
            **{k:tuple(sample[k]) for k in ('actual_q','target_q','actual_qd','target_qd')},
            **{k:sample[k] for k in ('running_motion','raw_running_motion','motion_state','estop')})
        a._snapshot=snap
        from app.robots.finite_position_adapter import asdict,digest
        a._position_config=digest(asdict(a.settings))
        binding=a.bind_position_generation(1)
        def session():
            return FieldGlideSession(a,binding,heartbeat=lambda:NS(received_ns=clock.now_ns(),
                frame=frame(91,True,session_id='quest-replay')),authorize=lambda:None,recorder=None,clock=clock.now_ns)
        old=session()
        with pytest.raises(ValueError,match='pose_unverified'):
            session().inherit_grasp_after_verified_stop(old)
        control.machine.observe_grip(False)
        control.machine.arm()
        control.machine.observe_grip(True)
        control.latest.publish(frame(227,True,session_id='quest-replay'),clock.now_ns())
        control._install_position_session()
        old=control.finite_position_session
        old.headset_session='quest-replay'
        old.short_input_gap=True
        async def abort(reason):
            assert reason==StopReason.STALE
        async def stop(reason):
            assert reason==StopReason.STALE
            control._advance_control_generation()
            if not confirmed:
                control._latch_stop_unverified()
            return confirmed
        old.abort=abort
        control._stop_backend=stop
        await control._pause_sweep_for_release(old,boundary=False)
        f=control.finite_position_session
        if not confirmed:
            assert control._stop_unverified and f is old and not c.write_calls
            return
        assert isinstance(f,FieldGlideSession) and f is not old and f.phase=='hold'
        assert not control._fault and not control._stop_unverified
        p=snap.actual_tcp.p
        error=angle(snap.actual_tcp.q,f.orientation_at('side',p))
        assert math.degrees(error)==pytest.approx(1.48865,abs=.001)
        def offer(i,sweep):
            f.offer(PositionIntent('xr-finite-test',f.binding.generation,i,clock.now_ns(),'release' if sweep is None else 'held',
                                   (0.,)*3,sweep=sweep))
        with pytest.raises(ValueError,match='requires_release'):offer(1,(0.,)*3)
        offer(2,None)
        offer(3,(0.,)*3)
        w=f.workspaces['side']
        assert f.phase=='ready'
        assert f.sweep_aim(w,snap,p,p)==pytest.approx(p)
        assert not f._arc
        assert f._start_limit(f.gate.latest)==pytest.approx(math.radians(3))
        assert f._start_limit(NS(sweep=None,spin=1,grasp_pose=None))==pytest.approx(math.radians(1))
        clock.advance_ms(20)
        offer(4,(.036,0.,0.))
        aim=f.sweep_aim(w,snap,p,p)
        cmd=f.next_command(w,aim,None,snap)
        assert cmd is not None and not f._arc
        end,q=a.position_model.forward(cmd[1])
        assert angle(q,f.orientation_at('side',end))<=math.radians(1)
        assert not c.write_calls
        from scipy.spatial.transform import Rotation
        tilted=(Rotation.from_quat(snap.actual_tcp.q)*Rotation.from_euler('x',8,degrees=True)).as_quat()
        a._snapshot=replace(snap,actual_tcp=Pose(p=p,q=tilted))
        with pytest.raises(ValueError,match='pose_unverified'):session().inherit_grasp_after_verified_stop(old)
        a._snapshot=replace(snap,actual_qd=(.1,)*6)
        with pytest.raises(ValueError,match='motion_unverified'):session().inherit_grasp_after_verified_stop(old)
        a._snapshot=replace(snap,captured_ns=clock.now_ns()-101000000)
        with pytest.raises(ValueError,match='sample_stale'):session().inherit_grasp_after_verified_stop(old)
    finally:
        await a.disconnect()


async def test_correction_must_converge_from_both_branches():
    from math import radians
    from app.v11.field_recovery import correction_path_ok
    ok=[2.5,2,1.3,.9,.7]
    def valid(path):
        return correction_path_ok(list(map(radians,path)),radians(1))
    assert valid(ok+ok)
    for bad in ([3.1,*ok[1:]],[2.5,2,2.1,.8,.7],[2.5,2,1.3,1.2,1.1],[float('nan'),*ok[1:]],ok[:-1]):
        assert not valid(ok+bad) and not valid(bad+ok)


async def test_fault_poll_cannot_resolve_stop_or_force_terminal_task_again():
    control,a,c,clock=await rig()
    try:
        calls=[]
        async def task(i):
            calls.append(i)
            return 'FINISHED'
        c.running_motion=71
        c.get_motion_state=task
        await a._read_snapshot(read_purpose='stop_verification')
        control._latch_backend_fault('grasp_recovery_pose_unverified')
        for _ in range(3):
            clock.advance_ms(150)
            await control.state_message()
            assert control._stop_unverified and control._pending_stop_completion
            assert control.mode.value=='FAULT' and control._fault=='grasp_recovery_pose_unverified'
        assert calls==[71] and not c.write_calls
        c.running_motion=72
        await control.state_message()
        assert calls==[71,72] and control._stop_unverified
    finally:
        await a.disconnect()


web=runpy.run_path(str(Path(os.environ['FIELD_TEST_PACKAGE'])/'scripts/run_finite_position_web.py'))


async def test_manual_entry_matches_assembled_release_without_starting_it():
    from app.v11.field_session import DirectFieldSession as FieldGlideSession
    from app.v11.direct_follow import FixedPlanner
    from scripts.check_ar60_release import check,manifest_for,release_id
    package=Path(os.environ['FIELD_TEST_PACKAGE'])
    manual=runpy.run_path(str(Path(__file__).with_name('ar200_console.py')))
    assert manual['APP'].resolve()==package.resolve()
    assert check(package,True)[1]==[]
    assert manual['RELEASE']==release_id(manifest_for(package))
    assert manual['PROFILE']==web['PROFILE']==FieldGlideSession.lead_profile
    assert manual['J1_CAP']==FieldGlideSession.planner_class.j1_limit_rad==.50
    assert FieldGlideSession.planner_class is FixedPlanner
    assert (web['OPERATOR_RETURN_CONFIRM']+'_V11_J1_SPRINT_200_050_REJOIN'
            +web['GRASP_CONFIRM_SUFFIX']+'_AR60_SPATIAL_SMOOTH_V1')==manual['V11_CONFIRM']


def recorded():
    # Redacted timing fixture. When the archive is present, check actual events
    # and drive the replay from their monotonic times, never from wall time.
    expected=(114606700,149679100,114179200,[183448800,392018700,606153600])
    if not os.environ.get('FIELD_TRACE'):
        return expected
    with Path(os.environ['FIELD_TRACE']).open(encoding='utf-8-sig') as src:
        rows=[json.loads(line) for line in src]
    def first(kind):
        return next(e for e in rows if e['kind']==kind)
    request=first('stop_requested')
    before=rows[:rows.index(request)]
    last=next(e for e in reversed(before) if e['kind']=='vr_frame')
    state=next(e for e in reversed(before) if e['kind']=='robot_state_sample')['state']
    assert state['mode']=='READY' and last['frame']['seq']==226 and not last['frame']['right']['grip']
    state_sample=next(e for e in reversed(before) if e['kind']=='robot_kinematics')
    assert state_sample['robot_state']=='IDLE' and state_sample['raw_running_motion']==0
    assert not any(state_sample['actual_qd']) and state_sample['estop'] is None
    gap=next(e for e in rows if e['kind']=='sweep_headset_arrival_gap' and e['previous_seq']==226)
    assert gap['sequence']==227 and not gap['transport_grip'] and gap['tracking_valid']
    d=first('stop_diagnostics')
    rpc,=d['rpc_calls']
    assert request['reason']==d['reason']=='stale' and d['latched_fault']=='stop_incomplete'
    assert rpc['method']=='stop_move' and rpc['outcome']=='returned'
    assert all(s['raw_robot_state']=='IDLE' and s['stationary'] and s['estop'] is None
               and not s['raw_running_motion'] and not s['joint_drift_rad'] and not s['tcp_drift_m']
               for s in d['samples'])
    data=(request['server_mono_ns']-last['server_mono_ns'],round(gap['arrival_gap_ms']*1e6),
          rpc['completed_ns']-rpc['started_ns'],
          [s['observed_ns']-d['verification_started_ns'] for s in d['samples']])
    assert data==expected
    return data


async def rig(*,before_connect=None,at_ready=False):
    settings,c,clock=profile()
    if at_ready:
        from app.commissioning.finite_position_site import MdhPositionModel
        from app.robots.lebai_codec import pose_to_lebai
        from app.schemas.messages import Pose
        c.model=MdhPositionModel.from_settings(settings)
        c.start=c.goal=(0.,-.7854,1.5708,-.7854,1.57,0.)
        p,q=c.model.forward(c.start)
        settings=replace(settings,teleop_ready_q=c.start,startup_tcp_min_m=tuple(x-.01 for x in p),
                         startup_tcp_max_m=tuple(x+.01 for x in p))
        for side in ('actual','target'):
            c.kin_data[side+'_joint_pose']=list(c.start)
            c.kin_data[side+'_tcp_pose']=pose_to_lebai(Pose(p=p,q=q))
        async def factor():return 100
        c.get_velocity_factor=factor
    c.window=web['WebWindow'](lambda:None,clock=clock.now_ns,arm_sweep=True,continuous_sweep=True,
                               grasp_controls=True,prepare_current_target=c.start,operator_confirmed_return=True)
    async def unexpected(*args):
        raise AssertionError('unexpected actuator entry')
    c.movel=c.towardj=unexpected
    async def factory(ip):
        assert ip==settings.ip
        c.window.entry('connect')
        c.window.native_entries['connect']+=1
        return web['WindowClient'](c,c.window)
    settings=replace(settings,gripper=replace(settings.gripper,max_force_percent=30))
    a=RealFinitePositionAdapter(settings,client_factory=factory,position_model=c.model,
        authorize=c.window.check,clock=clock.now_ns,sleep=clock.sleep,allow_vr=True,arm_sweep=True,
        continuous_sweep=True,grasp_controls=True)
    a.ar60_enabled=True
    control=rc.RobotControl(backend=a,latest=rc.LatestVRFrame(),clock=clock,recorder=NoopRecorder(),
                            prepare_on_arm=True,explicit_preparation=True)
    if before_connect:
        before_connect(a,c,clock)
    await a.connect()
    if before_connect:
        return control,a,c,clock
    await control.connect()
    control.latest.publish(frame(226,False,session_id='desktop-test'),clock.now_ns())
    await control.tick()
    assert control.mode.value=='READY' and not c.write_calls
    return control,a,c,clock


@pytest.mark.parametrize('delay',[.25,.90,1.10])
async def test_connection_budget(delay):
    import asyncio
    left=227398700
    if os.environ.get('FIELD_START_TRACE'):
        with Path(os.environ['FIELD_START_TRACE']).open(encoding='utf-8-sig') as src:
            events=[json.loads(line) for line in src]
        fault=next(e for e in events if e['kind']=='snapshot_read_failed')
        assert fault['read_purpose']=='connection' and fault['reason']=='sdk_timeout:get_motion_state'
        rpc=next(e['calls']['get_motion_state'] for e in events if e['kind']=='snapshot_rpc_ownership')
        assert rpc['remote_result_unknown'] and rpc['outcome']=='timeout'
        assert round(rpc['timeout_s']*1e9)==left
    calls=[]
    clients=[]
    def install(a,c,clock):
        clients.append(c)
        c.running_motion=71
        original=a._read_snapshot_input_fields
        async def fields(client,latencies,deadline_ns,**kwargs):
            result=await original(client,latencies,deadline_ns,**kwargs)
            assert kwargs['read_purpose']=='connection'
            clock.value=deadline_ns-left
            return result
        a._read_snapshot_input_fields=fields
        async def read(i):
            calls.append(i)
            await asyncio.sleep(delay)
            clock.advance_ms(delay*1000)
            return 'FINISHED'
        c.get_motion_state=read
    if delay>1:
        with pytest.raises(BackendCommandError,match='sdk_timeout:get_motion_state'):
            await rig(before_connect=install)
    else:
        _,a,c,clock=await rig(before_connect=install)
        try:
            assert a._snapshot.motion_state=='FINISHED' and a._snapshot.running_motion is None
            assert clock.now_ns()-a._snapshot.captured_ns>=int(delay*1e9)
            assert not a._snapshot_calls.unknown_methods
        finally:
            await a.disconnect()
    assert calls==[71] and not clients[0].write_calls


@pytest.mark.parametrize('case',['arrival_gap','long_gap','tracking_loss','source_change'])
async def test_locked(case):
    age,gap,_,_=recorded()
    control,a,c,clock=await rig()
    try:
        generation=control._control_generation
        if case=='source_change':
            control.latest.publish(frame(227,False,session_id='headset-test'),clock.now_ns())
        elif case=='tracking_loss':
            control.latest.publish(frame(227,False,session_id='desktop-test',tracking_valid=False),clock.now_ns())
        else:
            clock.value+=age if case=='arrival_gap' else 350_000_000
        await control.tick()
        assert not c.write_calls and a._stop_transaction is None
        assert control._control_generation==generation+1 and not control._preparation_unlocked()
        await control.tick()
        assert control._control_generation==generation+1
        clock.value+=gap-age
        control.latest.publish(frame(228,False,session_id='headset-test'),clock.now_ns())
        await control.tick()
        assert control.mode.value=='READY' and not control._fault and not c.write_calls
        await control.arm()
        assert control._preparation_unlocked() and not c.write_calls
    finally:
        await a.disconnect()


@pytest.mark.parametrize('case',['movej','towardj','movel','set_claw','no_history','moving','pending',
                                 'entered','source_after_A','measured_speed'])
async def test_no_bypass(case):
    control,a,c,clock=await rig()
    try:
        if case=='source_after_A':
            await control.arm()
            assert control._preparation_unlocked()
        elif case=='no_history':
            c.window.native_entries.clear()
        elif case=='moving':
            a._snapshot=replace(a._snapshot,running_motion=1)
        elif case=='pending':
            a._motion_write_stop_required=True
        elif case=='entered':
            c.window.entry('towardj')
        elif case=='measured_speed':
            a._snapshot=replace(a._snapshot,actual_qd=(.1,)*6)
        else:
            c.window.native_entries[case]+=1
        clock.advance_ms(115)
        if case=='source_after_A':
            control.latest.publish(frame(227,False,session_id='headset-test'),clock.now_ns())
        await control.tick()
        assert c.write_calls==[('stop_move',)]
    finally:
        await a.disconnect()


async def test_unknown_and_fault_never_count_as_idle():
    from app.v11.field_idle import locked_before_first_action
    control,a,c,_=await rig()
    try:
        assert locked_before_first_action(control)
        for owner in (a._motion_calls,a._snapshot_calls):
            owner.unknown_methods.add('pending')
            assert not locked_before_first_action(control)
            owner.unknown_methods.clear()
        a._latched_fault='stop_unverified'
        assert not locked_before_first_action(control)
    finally:
        await a.disconnect()


@pytest.mark.parametrize('after_stop',[False,True])
async def test_waiting_for_second_a(after_stop):
    control,a,c,clock=await rig()
    try:
        if after_stop:
            await a.stop(StopReason.GRIP_RELEASED)
        def publish(i):
            control.latest.publish(frame(i,False,session_id='quest-test'),clock.now_ns())
        publish(230)
        await control.tick()
        await control.arm()
        before=list(c.write_calls)
        delays=[187.6153,114.8902,169.0834,136.4437,161.7612,120.5395]
        if os.environ.get('FIELD_B_TRACE'):
            with Path(os.environ['FIELD_B_TRACE']).open(encoding='utf-8-sig') as source:
                events=[json.loads(line) for line in source]
            start=next(e['server_mono_ns'] for e in events if e['kind']=='teleop_session_lifecycle')
            actual=[e['arrival_gap_ms'] for e in events if e['kind']=='sweep_headset_arrival_gap'
                    and (48.8<(e['server_mono_ns']-start)/1e9<52.6 or 121.8<(e['server_mono_ns']-start)/1e9<122)]
            assert actual==pytest.approx(delays)
            delays=actual
        for i,delay in enumerate(delays,231):
            clock.advance_ms(105)
            await control.tick()
            assert control._preparation_unlock is not None and not control._preparation_unlocked()
            clock.advance_ms(delay-105)
            publish(i)
            await control.tick()
            assert control._preparation_unlocked() and c.write_calls==before
        clock.advance_ms(250)
        await control.tick()
        assert not control._preparation_unlocked()
    finally:
        await a.disconnect()


@pytest.mark.parametrize('prepared',[False,True])
async def test_web_owner_can_rejoin_only_after_cleanup(prepared):
    import asyncio
    from types import SimpleNamespace
    from starlette.websockets import WebSocket
    from app.api.teleop_ws import teleop_websocket
    from app.v11.field_rejoin import OperatorRun
    control,a,c,clock=await rig(at_ready=prepared)
    run=OperatorRun(c.window)
    async def ready():
        tick=1
        async def heartbeat(seconds):
            nonlocal tick
            await clock.sleep(seconds)
            tick+=1
            current=control.latest.snapshot().frame
            control.latest.publish(frame(current.seq+tick,False,session_id=current.session_id),clock.now_ns())
        a._sleep=heartbeat
        await control.prepare()
        assert control.mode.value=='ARMED'
        assert control.finite_position_session is not None
    state=SimpleNamespace(control=control,operator_run=run,real_control_session_ended=run,
        teleop_owner=None,teleop_owner_lock=asyncio.Lock(),teleop_sender_tasks=set(),latest=control.latest)
    app=SimpleNamespace(state=state)
    async def page(cookie, action=None, closing_read=False):
        sent=[]
        started=asyncio.Event()
        read_done=asyncio.Event()
        original=c.get_tcp
        async def pending_display():
            c.get_tcp=original
            started.set()
            await asyncio.sleep(.025)
            result=await original()
            read_done.set()
            return result
        async def receive():
            if not sent:
                return {'type':'websocket.connect'}
            if closing_read and getattr(receive,'first_frame',False):
                await started.wait()
                return {'type':'websocket.disconnect','code':1000}
            if action:
                await action()
            if closing_read:
                c.get_tcp=pending_display
                receive.first_frame=True
                current=control.latest.snapshot().frame
                new=frame(current.seq+1,False,session_id=current.session_id)
                return {'type':'websocket.receive','text':new.model_dump_json()}
            return {'type':'websocket.disconnect','code':1000}
        async def send(data): sent.append(data)
        ws=WebSocket({'app':app,'type':'websocket','scheme':'wss',
            'headers':[(b'host',b'lab'),(b'origin',b'https://lab'),(b'cookie',cookie)],
            'query_string':b'control=operator'},receive,send)
        try:
            await asyncio.wait_for(teleop_websocket(ws),4)
        finally:
            if closing_read:c.get_tcp=original
        if closing_read:assert read_done.is_set(), 'closing page cancelled an idle display read'
        return sent
    try:
        async def first():
            assert (await page(b''))[-1]['code']==4409
            control.latest.publish(frame(227,False,session_id='quest-first'),clock.now_ns())
            await control.tick()
            await control.arm()
            assert control._preparation_unlocked()
            if prepared: await ready()
        result=await page(b'',first)
        header=dict(result[0]['headers'])[b'set-cookie']
        assert b'Secure' in header and b'HttpOnly' in header and b'SameSite=Strict' in header
        cookie=header.split(b';')[0]
        assert not run.is_set() and run.releases==1
        assert (await page(b'wrong=1'))[-1]['code']==1008
        for i in range(5):
            before=control.control_generation
            async def rejoined():
                assert control.mode.value=='READY' and control.control_generation>before
                assert state.latest is control.latest and control.latest.snapshot() is None
                assert control._last_frame_id is None and control._preparation_unlock is None
                with pytest.raises(RuntimeError,match='prepare_requires_unlock'):
                    await control.prepare()
                control.latest.publish(frame(1,False,session_id=f'quest-client-{i}'),clock.now_ns())
                await control.tick()
                await control.arm()
                assert control._preparation_unlocked()
                if prepared: await ready()
            await page(cookie,rejoined,closing_read=prepared and i==2)
            assert run.releases==i+2 and not run.is_set()
            assert state.teleop_owner is None and not state.teleop_sender_tasks
            assert control.mode.value=='DISCONNECTED'
        assert c.window.native_entries['connect']==1
        assert all(k in c.window.READS or k in ('connect','stop_move')
                   for k,v in c.window.native_entries.items() if v)
        run.set()
        assert (await page(cookie))[-1]['code']==4410
    finally:
        await a.disconnect()


@pytest.mark.parametrize('condition',['write','snapshot','motion','owner','cleanup','stop','grant'])
async def test_unsafe_close_ends_run(condition):
    from app.v11.field_rejoin import OperatorRun,settled
    control,a,c,clock=await rig()
    run=OperatorRun(c.window)
    try:
        await control.on_disconnect()
        control.latest=rc.LatestVRFrame()
        assert settled(control,c.window)
        if condition=='write': c.window.write_failed=True
        if condition=='snapshot': a._snapshot_calls.unknown_methods.add('get_motion_state')
        if condition=='motion': a._motion_calls.unknown_methods.add('towardj')
        if condition=='stop': control._stop_unverified=True
        if condition=='grant': control._preparation_unlock=object()
        run.finish_owner(control,RuntimeError() if condition=='owner' else None,
                        RuntimeError() if condition=='cleanup' else None)
        assert run.is_set() and run.failed
    finally:
        await a.disconnect()


async def test_disarm_ack_lost_after_transport_close_is_not_an_sdk_fault():
    from types import SimpleNamespace
    from starlette.websockets import WebSocketDisconnected,WebSocketState
    from app.v11.field_rejoin import closed_transport
    ws=SimpleNamespace(client_state=WebSocketState.CONNECTED,application_state=WebSocketState.CONNECTED)
    exc=WebSocketDisconnected('Cannot call "send" once a close message has been sent.')
    assert not closed_transport(ws,exc)
    ws.application_state=WebSocketState.DISCONNECTED
    assert closed_transport(ws,exc)
    assert not closed_transport(ws,RuntimeError(str(exc)))
    assert not closed_transport(ws,BackendCommandError('snapshot_rpc_result_unknown'))


async def test_actual_disarm_ack_while_browser_sender_already_closed():
    import asyncio
    from types import SimpleNamespace
    from starlette.websockets import WebSocket,WebSocketState
    from app.api.teleop_ws import teleop_websocket
    from app.v11.field_rejoin import OperatorRun
    control,a,c,clock=await rig()
    run=OperatorRun(c.window)
    state=SimpleNamespace(control=control,operator_run=run,real_control_session_ended=run,
        teleop_owner=None,teleop_owner_lock=asyncio.Lock(),teleop_sender_tasks=set(),latest=control.latest)
    sent=[]
    async def receive():
        if not sent:return {'type':'websocket.connect'}
        ws.application_state=WebSocketState.DISCONNECTED
        return {'type':'websocket.receive','text':json.dumps(
            {'v':1,'type':'disarm','request_id':'leaving-page'})}
    async def send(message): sent.append(message)
    ws=WebSocket({'app':SimpleNamespace(state=state),'type':'websocket','scheme':'wss',
        'headers':[(b'host',b'lab'),(b'origin',b'https://lab')],
        'query_string':b'control=operator'},receive,send)
    try:
        await asyncio.wait_for(teleop_websocket(ws),3)
        assert run.releases==1 and not run.failed and not run.is_set()
        assert control.mode.value=='DISCONNECTED' and state.teleop_owner is None
        assert c.window.native_entries['stop_move']==1 and a.real_sweep_idle_after_confirmed_stop()
    finally:
        await a.disconnect()


async def test_wait_for_release_is_bound_to_owner_and_cannot_revive_failure():
    import asyncio
    from types import SimpleNamespace
    from app.v11.field_rejoin import OperatorRun,COOKIE
    run=OperatorRun(None)
    run._token='first'
    run.begin_close()
    task=asyncio.create_task(run.wait_previous(SimpleNamespace(cookies={COOKIE:'first'})))
    await asyncio.wait_for(run.wait_previous(SimpleNamespace(cookies={})),.2)
    assert not task.done()
    run.finish_owner(None,RuntimeError('lost'),None)
    await asyncio.wait_for(task,.2)
    assert run.failed and run.is_set() and not run.allows_browser(SimpleNamespace(cookies={COOKIE:'first'}))


async def test_console_exit_signals_server_even_without_headset():
    import asyncio
    from app.v11.field_rejoin import OperatorRun,watch_console
    run=OperatorRun(None)
    r,w=os.pipe()
    try:
        watch_console(run,r)
        os.close(w)
        await asyncio.wait_for(run.wait(),2)
        assert not run.failed
    finally:
        os.close(r)


async def test_display_with_short_budget_defers_without_claiming_finished():
    import asyncio
    _,a,c,clock=await rig()
    try:
        calls=[]
        async def task(i):
            calls.append(i)
            # The RPC owner uses event-loop time, separate from the fixture's
            # snapshot clock. Exercise its actual timeout on the old package.
            await asyncio.sleep(.115)
            clock.advance_ms(115)
            return 'FINISHED'
        c.get_motion_state=task
        left=79976500
        if os.environ.get('FIELD_B_TRACE'):
            with Path(os.environ['FIELD_B_TRACE']).open(encoding='utf-8-sig') as source:
                events=[json.loads(line) for line in source]
            call=next(e['calls']['get_motion_state'] for e in events if e['kind']=='snapshot_rpc_ownership')
            assert call['outcome']=='timeout' and round(call['timeout_s']*1e9)==left
        c.running_motion=71
        original=a._read_snapshot_input_fields
        async def slow_fields(client,latencies,deadline_ns,**kwargs):
            result=await original(client,latencies,deadline_ns,**kwargs)
            if kwargs['read_purpose']=='state':
                clock.value=deadline_ns-left
            return result
        a._read_snapshot_input_fields=slow_fields
        sample=await a._read_snapshot(read_purpose='state')
        assert sample.running_motion==71 and sample.motion_state is None
        assert not calls and not a._snapshot_calls.unknown_methods
        sample=await a._read_snapshot(read_purpose='stop_verification')
        assert sample.motion_state=='FINISHED' and sample.running_motion is None
        assert calls==[71]
    finally:
        await a.disconnect()


async def test_page_defers_during_stop_even_with_full_budget():
    _,a,c,clock=await rig()
    try:
        c.running_motion=15
        c.motion_state='FINISHED'
        async with a._stop_lock:
            state=await a._read_snapshot(read_purpose='state')
            assert state.running_motion==15 and state.motion_state is None
            checked=await a._read_snapshot(read_purpose='stop_verification')
            assert checked.motion_state=='FINISHED' and checked.running_motion is None
        assert not c.write_calls and not a._snapshot_calls.unknown_methods
    finally:
        await a.disconnect()


@pytest.mark.parametrize('broken',['lost','release','late'])
async def test_first_click_cannot_cross_interruption(broken):
    control,a,c,clock=await rig()
    try:
        await control.arm()
        clock.advance_ms(204.3608 if broken=='late' else 10)
        control.latest.publish(frame(227,broken=='release',tracking_valid=broken!='lost',
                                     session_id='desktop-test'),clock.now_ns())
        clock.advance_ms(5)
        control.latest.publish(frame(228,False,session_id='desktop-test'),clock.now_ns())
        assert not control._preparation_unlocked()
        with pytest.raises(RuntimeError,match='prepare_requires_unlock'):
            await control.prepare()
        assert not c.write_calls
    finally:
        await a.disconnect()


@pytest.mark.parametrize('case',['initial','new_epoch','late','still_moving','unstable'])
async def test_verification(case):
    _,_,rpc_ns,times=recorded()
    control,a,c,clock=await rig()
    try:
        if case=='new_epoch':
            a._begin_motion_epoch()
        if case=='late':
            times[-1]=1_000_000_000
        elif case in ('still_moving','unstable'):
            times+=[810_000_000,1_010_000_000]
        sample=await a._read_snapshot()
        origin=None
        stop=c.stop_move
        async def reply():
            await stop()
            clock.value+=rpc_ns
        c.stop_move=reply
        ticks=iter(times)
        async def feedback(**kwargs):
            nonlocal origin
            assert kwargs['read_purpose']=='stop_verification'
            if origin is None:
                origin=clock.value
            offset=next(ticks)
            assert clock.value<=origin+offset
            clock.value=origin+offset
            qd=.1 if case=='still_moving' or (case=='unstable' and offset==times[2]) else 0.
            return replace(sample,captured_ns=clock.value,actual_qd=(qd,)*6)
        a._read_snapshot=feedback
        if case in ('late','still_moving','unstable'):
            with pytest.raises(BackendCommandError,match='stop_incomplete'):
                await a.stop(StopReason.STALE)
            assert a._latched_fault=='stop_incomplete' and not a._stop_transaction.confirmed
        else:
            await a.stop(StopReason.STALE)
            assert a._stop_transaction.confirmed and not a._latched_fault
            assert clock.value-origin==606153600
        assert c.write_calls==[('stop_move',)]
    finally:
        await a.disconnect()


@pytest.mark.parametrize('race',['release','B','disconnect','lost','cancel','stale','tracking'])
async def test_direct_release_fence(race):
    """One stop request and one verification even on teardown or slow reply."""
    import asyncio
    from app.v11.field_session import DirectFieldSession
    control,a,c,clock=await rig(at_ready=True)
    try:
        seq=227
        def beat():
            nonlocal seq
            seq+=1
            control.latest.publish(frame(seq,False,session_id='quest-test'),clock.now_ns())
        async def heartbeat(seconds):
            await clock.sleep(seconds)
            beat()
        a._sleep=heartbeat
        beat()
        await control.tick()
        await control.arm()
        await control.prepare()
        s=control.finite_position_session
        assert type(s) is DirectFieldSession
        initial=type('Initial',(),dict(sweep=(0.,)*3,spin=0))()
        assert not s.handoff_release(initial)
        s._grip_up=True
        assert not s.handoff_release(initial)
        a._begin_motion_epoch()
        s.motion_id=9
        s.gate.released=True
        a.position_busy=a._motion_accepted=a._motion_write_stop_required=True
        assert s.handoff_release(initial)
        if race=='tracking':
            s.release_pending=False
            s.phase='fault'
            s.reason='position_headset_input_unavailable'
        saved=control.control_generation
        entered,complete=asyncio.Event(),asyncio.Event()
        calls=[]
        old=c.stop_move
        async def delayed():
            calls.append(1)
            entered.set()
            await complete.wait()
            clock.advance_ms(3100 if race=='lost' else 1450)
            await old()
        c.stop_move=delayed
        original=control._install_position_session
        def install():
            if race=='stale':
                clock.advance_ms(135)
            original()
        control._install_position_session=install
        stopping=asyncio.create_task(control.tick())
        await asyncio.wait_for(entered.wait(),1)
        assert s.closed and control._grip_stop_in_progress
        assert control.control_generation>saved
        with pytest.raises(RuntimeError,match='position_busy'):
            await control.command_gripper(.5)
        other=None
        if race=='B':
            other=asyncio.create_task(control.disarm())
        if race=='disconnect':
            other=asyncio.create_task(control.on_disconnect())
        if race=='cancel':
            stopping.cancel()
        await asyncio.sleep(0)
        assert calls==[1] and not a._stop_transaction.confirmed
        complete.set()
        if race=='cancel':
            with pytest.raises(asyncio.CancelledError):
                await stopping
        else:
            await stopping
        if other:
            await other
        assert calls==[1]
        if race=='lost':
            assert control._stop_unverified and a._latched_fault
            assert control.mode.value=='FAULT'
        else:
            assert a._stop_transaction.confirmed and not control._fault
            if race=='release':
                assert control.finite_position_session is not s
                assert control.finite_position_session.phase=='ready'
                assert control.finite_position_session.gate.latest is None
            elif race=='disconnect':
                assert control.mode.value=='DISCONNECTED'
            elif race in ('B','stale','tracking'):
                assert control.mode.value=='DISARMED'
                assert control.finite_position_session is None
    finally:
        await a.disconnect()


async def test_isolated_direct_terminal_identity(monkeypatch):
    from types import SimpleNamespace as NS
    from tests.robots.test_docker_pose_observation import rig as simulator
    a=simulator()
    a.position_pose_follow_vr=False
    a.direct_docker=a.position_arm_sweep_vr=True
    a._docker_admission={'port':13030}
    a._docker_test_container='offline'
    a._motion_calls=NS(unknown_methods=set())
    a._latched_fault=None
    calls=[]
    async def read(self,client,task,*args):
        calls.append(task)
        return 'RUNNING' if task==9 else 'FINISHED'
    monkeypatch.setattr(RealFinitePositionAdapter,'_read_retained_task_state',read)
    async def sample(task=7,purpose='position_progress'):
        return await a._read_retained_task_state(a._client,task,{},1,purpose)
    assert await sample()=='FINISHED'
    assert await sample()=='FINISHED'
    await sample(purpose='state')
    assert calls==[7]
    await sample(purpose='stop_verification')
    a._pump.generation+=1
    await sample()
    a.position_binding=object()
    await sample()
    a._motion_calls.unknown_methods.add('towardj')
    await sample()
    assert calls==[7]*5
    a._motion_calls.unknown_methods.clear()
    assert await sample(9)==await sample(9)=='RUNNING'
    await sample()
    assert calls[-3:]==[9,9,7]
    a.direct_docker=False
    await sample()
    assert len(calls)==9
