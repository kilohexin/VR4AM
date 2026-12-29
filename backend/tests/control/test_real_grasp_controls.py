"""Run the real AR grasp profile with a model-backed, in-memory SDK."""
import asyncio
from dataclasses import asdict, replace
import math
import os

import pytest
from scipy.spatial.transform import Rotation

from app.api.teleop_ws import _parse_message
from app.commissioning.finite_position_site import MdhPositionModel
from app.control.robot_control import LatestVRFrame, RobotControl
from app.recording.noop import NoopRecorder
from app.robots.finite_position_web import RealFinitePositionAdapter
from app.robots.lebai_codec import pose_from_lebai, pose_to_lebai
from app.schemas.messages import Pose, TeleopMode, VRFrame
from scripts.run_finite_position_web import WebWindow, WindowClient
from tests.robots.fake_lebai import FakeLebaiClient
from tests.robots.test_finite_position_web import profile


@pytest.mark.parametrize('case', [*(['ar60_field_resume','ar60_field_release','ar60_field_progress',
                                     'ar60_field_drain'] if os.environ.get('FIELD_TEST_PACKAGE') else []),
                                  'ar60_positive','ar60_negative','full_sequence','outside_switch_area','unknown_movel','wrong_movel_branch',
                                  'refused_claw','claw_audit','slow_claw','cancel_pending_claw','stop_pending_claw',
                                  'exit_pending_claw','arm_still_moving','claw_encoder_step','websocket_pending_claw',
                                  'edge_tracking','grip_encoder_step','sweep_slow_reply','sweep_missing_reply',
                                  'claw_single_snapshot','claw_preflight_not_idle','claw_snapshot_expires_while_recording'])
async def test_real_grasp_controls_with_owned_sdk_and_unchanged_sweep(case, monkeypatch):
    settings, _, clock = profile()
    ready = (0.,.8,-1.6,.8-math.pi,math.pi/2,0.)
    settings = replace(settings,expected_tcp=replace(settings.expected_tcp,x=.010,y=-.015,z=.21))
    model = MdhPositionModel.from_settings(settings)
    center, _ = model.forward(ready)
    settings = replace(settings,teleop_ready_q=ready,
        startup_tcp_min_m=tuple(x-.12 for x in center),
        startup_tcp_max_m=tuple(x+.12 for x in center))
    if case.startswith("ar60_"):
        ready=(.37,.8,-1.6,.8,math.pi/2,0.)
        center,_=model.forward(ready)
        settings=replace(settings,teleop_ready_q=ready,
            startup_tcp_min_m=tuple(x-.45 for x in center),startup_tcp_max_m=tuple(x+.45 for x in center),
            control=replace(settings.control,max_joint_speed_radps=1.5,
                            max_joint_acceleration_radps2=9. if case.startswith('ar60_field_') else 5.))
    if case=='edge_tracking':
        settings = replace(settings,startup_tcp_min_m=(*settings.startup_tcp_min_m[:2],center[2]-.012))
    if case=='outside_switch_area':
        initial = (.14,*ready[1:])
    else:
        initial = ready
    claw_entered, claw_reply = asyncio.Event(), asyncio.Event()
    sweep_reply = asyncio.Event()

    class Native(FakeLebaiClient):
        crossed_soft_floor = False

        def establish(self,q):
            p,orientation = model.forward(q)
            pose = pose_to_lebai(Pose(p=p,q=orientation))
            for label in ('actual','target'):
                self.kin_data[label+'_joint_pose'] = list(q)
                self.kin_data[label+'_tcp_pose'] = pose

        async def kinematics_inverse(self,pose,seed):
            self.ik_calls.append((pose,seed))
            self.ik_target = list(session.kinematics.inverse(pose_from_lebai(pose),seed,local_limit=.35))
            return self.ik_target

        async def movel(self,pose,a,v,t,r):
            self.write_calls.append(('movel',pose,a,v,t,r))
            if case=='unknown_movel':
                raise TimeoutError
            recorded, command = (pose_from_lebai(value) for value in (self.ik_calls[-1][0],pose))
            assert math.dist(recorded.p,command.p)<1e-9
            assert (Rotation.from_quat(recorded.q).inv()*Rotation.from_quat(command.q)).magnitude()<1e-9
            result = list(self.ik_target)
            if case=='wrong_movel_branch':
                result[5]+=.06
            self.establish(result)
            self.running_motion = len(self.write_calls)
            return self.running_motion

        async def towardj(self,q,a,v,t,r):
            self.write_calls.append(('towardj',q,a,v,t,r))
            self.establish(q)
            if case=='grip_encoder_step':
                self.kin_data['actual_joint_speed'] = [0.]*6
            if case=='edge_tracking' and not self.crossed_soft_floor:
                from app.control.real_arm_sweep import SWEEP_EDGE_RESERVE_M

                p,orientation=model.forward(q)
                if p[2]<=settings.startup_tcp_min_m[2]+SWEEP_EDGE_RESERVE_M+.00025:
                    target_pose=self.kin_data['target_tcp_pose']
                    overrun=Pose(p=(*p[:2],p[2]-.002264),q=orientation)
                    self.establish(session.kinematics.inverse(overrun,q,local_limit=.10))
                    self.kin_data['target_joint_pose']=list(q)
                    self.kin_data['target_tcp_pose']=target_pose
                    self.crossed_soft_floor=True
            self.running_motion = len(self.write_calls)
            if case in ('sweep_slow_reply','sweep_missing_reply'):
                await sweep_reply.wait()
            return self.running_motion

        async def set_claw(self,force,amplitude):
            await super().set_claw(force,amplitude)
            if case=='claw_audit':
                self.claw.update(amplitude=45,hold_on=True)
            if case in ('slow_claw','cancel_pending_claw','stop_pending_claw','exit_pending_claw','websocket_pending_claw'):
                claw_entered.set()
                await claw_reply.wait()

    native = Native()
    native.tcp = asdict(settings.expected_tcp)
    native.running_motion = 0
    native.establish(initial)
    window = WebWindow(lambda:None,arm_sweep=True,continuous_sweep=True,grasp_controls=True)

    async def factory(ip):
        assert ip==settings.ip
        return WindowClient(native,window)

    adapter = RealFinitePositionAdapter(settings,client_factory=factory,position_model=model,
        authorize=window.check,allow_vr=True,arm_sweep=True,continuous_sweep=True,grasp_controls=True,
        clock=clock.now_ns,sleep=clock.sleep)
    adapter.ar60_enabled=True
    control = RobotControl(backend=adapter,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    input_seq = frame_seq = 0
    trigger = left_trigger = 0.
    rc = 'left_trigger' in VRFrame.model_fields
    field_test = bool(os.environ.get('FIELD_TEST_PACKAGE'))
    last_grip = None

    def heartbeat():
        nonlocal frame_seq
        frame_seq += 1
        control.latest.publish(VRFrame(v=1,type='vr_frame',session_id='quest-model',
            **({'left_trigger':left_trigger} if rc else {}),
            seq=frame_seq,client_mono_ms=frame_seq*(20 if field_test else 1),tracking_valid=True,visibility='visible',
            right=dict(p=[0,0,0],q=[0,0,0,1],grip=False,trigger=trigger)),clock.now_ns())

    def offer(kind='held',**fields):
        nonlocal input_seq,last_grip
        input_seq += 1
        # The field planner uses timestamps as well as sequence numbers.
        # Consecutive XR frames cannot be at one frozen fake-clock instant.
        if field_test and control.latest.snapshot().received_ns==clock.now_ns():
            clock.advance_ms(1)
        heartbeat()
        msg=dict(v=1,type='finite_position_input',session_id='xr-finite-model',
                 generation=control.control_generation,seq=input_seq,kind=kind,vector=[0,0,0],**fields)
        control.accept_position_input(_parse_message(msg),clock.now_ns())
        last_grip=fields.get('relative_sweep') if kind=='held' and not fields.get('spin') else None

    async def wait_for(predicate):
        async with asyncio.timeout(2.):
            while not predicate():
                # Keep the fake clock aligned to the actual 12 ms wait.
                # Charging 19 ms here plus the 1 ms frame tick made 6
                # scheduled callbacks consume 120 ms during a 72 ms read.
                clock.advance_ms(11 if field_test else 19)
                if field_test and last_grip is not None and session.phase in ('planning','executing'):
                    offer(relative_sweep=last_grip)
                else:
                    heartbeat()
                await asyncio.sleep(.012)

    async def finish():
        nonlocal session
        await wait_for(lambda: not session.busy)
        released=field_test and session.release_pending
        previous=session
        stops=window.native_entries['stop_move']
        await control.tick()
        if released:
            assert window.native_entries['stop_move']==stops+1
            assert adapter._stop_transaction.confirmed
            session=control.finite_position_session
            assert session is not None and previous.closed and session is not previous,control._fault
            assert session.gate.released and session.gate.latest is None
            heartbeat()

    try:
        await adapter.connect()
        heartbeat()
        assert (await adapter.preflight()).ready
        control.machine.mode = TeleopMode.ARMED
        control._install_position_session()
        session = control.finite_position_session
        assert control._position_status_message().spin_enabled
        assert control._position_status_message().grasp_pose=='side'
        p, q = model.forward(initial)
        assert (Rotation.from_quat(session.orientation_at('side',p)).inv()*Rotation.from_quat(q)).magnitude()<1e-7
        if case.startswith('ar60_field_'):
            from app.v11.field_session import DirectFieldSession as FieldGlideSession
            assert type(session) is FieldGlideSession
            session.configure_sweep(9.,1.,1.5)
            if case=='ar60_field_progress':
                events=[]
                monitor=adapter._schedule_sdk_diagnostic
                def record(event):
                    if event['kind']=='real_sweep_towardj_target':
                        events.append(event)
                    monitor(event)
                adapter._schedule_sdk_diagnostic=record
                solve=session.plan_at_slot
                solved=[]
                async def moving_hand(*args):
                    seq=input_seq
                    command=await solve(*args)
                    if command and not solved:
                        solved.append((seq,tuple(command[1])))
                        clock.advance_ms(10)
                        offer(relative_sweep=[0.,0.,.028])
                    return command
                session.plan_at_slot=moving_hand
                offer(relative_sweep=[0.,0.,0.])
                await control.tick()
                clock.advance_ms(20)
                offer(relative_sweep=[0.,0.,.022])
                await wait_for(lambda: events)
                assert events[0]['entry_input_seq']>events[0]['input_seq']==solved[0][0]
                assert native.write_calls[0][1]==pytest.approx(solved[0][1])
                offer('release')
                await finish()
                assert [row[0] for row in native.write_calls]==['towardj','stop_move']
                assert not control._fault and session.phase=='ready'
                return
            offer(relative_sweep=[0.,0.,0.])
            await control.tick()
            for i in range(12):
                clock.advance_ms(20)
                offer(relative_sweep=[.01*(i+1),0.,0.])
                await asyncio.sleep(.021)
            sent=len(native.write_calls)
            assert sent and session.tracking
            drain=case=='ar60_field_drain'
            clock.advance_ms(171 if drain else 113)
            offer(relative_sweep=[.35,0.,0.])
            await asyncio.sleep(.01)
            assert len(native.write_calls)==sent
            if case in ('ar60_field_resume','ar60_field_drain'):
                for delay in ((5,)*9 if drain else (2,3,10,10)):
                    clock.advance_ms(delay)
                    offer(relative_sweep=[.35,0.,0.])
                    if session._sync.deadline is not None:
                        assert len(native.write_calls)==sent
                    await asyncio.sleep(.003)
                assert session._sync.deadline is None
                for _ in range(6):
                    clock.advance_ms(20)
                    offer(relative_sweep=[.35,0.,0.])
                    await asyncio.sleep(.02)
                assert session.tracking and len(native.write_calls)>sent
                await wait_for(lambda: abs(native.write_calls[-1][1][0]-initial[0]-.35)<.0001)
                sent=len(native.write_calls)
                for i in range(10):
                    clock.advance_ms(20)
                    offer(relative_sweep=[.35+.005*(i+1),0.,0.])
                    await asyncio.sleep(.02)
                assert len(native.write_calls)>sent and session.tracking
                assert all(0<row[1][0]-native.write_calls[sent-1][1][0]<.06
                           for row in native.write_calls[sent:])
                sent=len(native.write_calls)
            clock.advance_ms(10)
            offer('release')
            await finish()
            assert not control._fault and session.phase=='ready',session.reason
            assert len(native.write_calls)==sent+1 and native.write_calls[-1][0]=='stop_move'
            assert all(row[0]=='towardj' and row[2:]==(9.,1.5,0.,0.) for row in native.write_calls[:sent])
            return
        if case.startswith('ar60_'):
            if field_test:
                from app.v11.field_session import DirectFieldSession as FieldGlideSession
                assert type(session) is FieldGlideSession
            else:
                from app.control.ar60_smooth import SmoothSweepSession
                assert type(session) is SmoothSweepSession
            events=[]
            original=adapter._schedule_sdk_diagnostic
            def monitor(event):
                if event['kind']=='real_sweep_towardj_target':
                    events.append(event)
                original(event)
            adapter._schedule_sdk_diagnostic=monitor
            sign=1 if case=='ar60_positive' else -1
            offer(relative_sweep=[0,0,0])
            await control.tick()
            for i in range(1,28):
                offer(relative_sweep=[sign*min(i*.035,.58),0.,0.])
                clock.advance_ms(20)
                await asyncio.sleep(.020)
            assert session.phase=='executing',session.reason
            initial_count=len(native.write_calls)
            offer('release')
            await finish()
            assert not control._fault and session.phase=='ready',session.reason
            assert len(native.write_calls)==initial_count+int(field_test)
            if field_test:
                assert native.write_calls[-1][0]=='stop_move'
            targets=native.write_calls[:initial_count]
            assert initial_count>=3 and initial_count==len(events)
            assert all(x[0]=='towardj' and x[2:]==(5.,1.5,0.,0.) for x in targets)
            if field_test:
                assert all(e['lead_profile']=='v11-step-fixed-200-050'
                           and e['commanded_distance_mm']<=200.00001 and e['motion_id'] for e in events)
                assert any(e['lead_kind']=='glide' and e['lead_limit_mm']==200 for e in events)
            else:
                assert all(e['lead_profile']=='ar60-spatial-smooth-v1' and e['commanded_distance_mm']<=60.00001 for e in events)
                from scripts.audit_ar60 import audit
                result = audit(events)
                assert result['unconfirmed']==0 and result['near_60']>0
                assert any(e['commanded_distance_mm']>59 and e['lead_kind']=='spatial' for e in events),events
            assert all(y['plan_started_ns']-x['plan_started_ns']>=100_000_000 for x,y in zip(events,events[1:]))
            assert all(0<=e['started_ns']-e['sample_ns']<100_000_000 for e in events)
            assert all(sign*(x[1][0]-initial[0])>0 and session.workspaces['side'].contains_feedback(model.forward(x[1])[0]) for x in targets)
            offer(relative_sweep=[0,0,0])
            await control.tick()
            for _ in range(6):
                offer(relative_sweep=[0,0,0])
                clock.advance_ms(20)
                await asyncio.sleep(.020)
            offer('release')
            await finish()
            assert session.phase=='ready' and initial_count+int(field_test)==len(native.write_calls)
            return
        if case in ('claw_single_snapshot','claw_preflight_not_idle','claw_snapshot_expires_while_recording'):
            reads = []
            monitored = adapter._read_snapshot

            async def watched_read(**kwargs):
                reads.append(kwargs['read_purpose'])
                return await monitored(**kwargs)

            monkeypatch.setattr(adapter, '_read_snapshot', watched_read)
            if case=='claw_preflight_not_idle':
                native.robot_state='MOVING'
                with pytest.raises(RuntimeError, match='gripper_command_preflight_failed:robot_not_idle'):
                    await control.command_gripper(.75)
                assert not native.write_calls
            elif case=='claw_snapshot_expires_while_recording':
                audit=control._record_critical

                async def delayed_audit(kind, fields):
                    if kind=='preflight_result':
                        clock.advance_ms(101)
                        heartbeat()
                    return await audit(kind, fields)

                monkeypatch.setattr(control, '_record_critical', delayed_audit)
                with pytest.raises(RuntimeError, match='robot_state_stale|position_snapshot_expired'):
                    await control.command_gripper(.75)
                assert not native.write_calls
            else:
                await control.command_gripper(.75)
                assert [x[0] for x in native.write_calls]==['set_claw']
            assert reads==['gripper']
            return
        if case in ('sweep_slow_reply','sweep_missing_reply'):
            offer(relative_sweep=[0.,0.,0.])
            await control.tick()
            offer(relative_sweep=[0.,0.,.008])
            await wait_for(lambda: window.native_entries['towardj']==1)
            for i in range(14):
                offer(relative_sweep=[0.,0.,.009+i*.0005])
                await control.tick()
                clock.advance_ms(20)
                await asyncio.sleep(.02)
            assert window.native_entries['towardj']==1
            assert adapter._motion_calls.snapshot()['pending_tasks']==1
            offer('release')
            if case=='sweep_slow_reply':
                # Still allow the known in-flight result after the release.
                with pytest.raises(ValueError, match='grasp_wait_for_arrival'):
                    offer(relative_sweep=[0.,0.,0.])
                clock.advance_ms(320)
                await asyncio.sleep(.32)
                assert window.native_entries['towardj']==1 and session.busy
                heartbeat()
                sweep_reply.set()
                await finish()
                assert session.phase=='ready' and not control._fault
                assert not adapter._motion_calls.unknown_methods
                assert window.native_entries['stop_move']==int(field_test)
            else:
                await wait_for(lambda: session.phase=='fault')
                assert not sweep_reply.is_set()
                assert adapter._motion_calls.unknown_methods=={'towardj'}
                assert adapter._motion_calls.last['towardj']['timeout_s']==1.
                assert adapter._latched_fault=='stop_unverified'
            assert window.native_entries['towardj']==1
            return
        if case=='grip_encoder_step':
            native.kin_data['actual_joint_speed'] = [.009587379924285258,0.,0.,0.,0.,0.]
            offer(relative_sweep=[0.,0.,0.])
            await control.tick()
            offer(relative_sweep=[0.,0.,.008])
            await wait_for(lambda: window.native_entries['towardj'] or session.phase=='fault')
            assert window.native_entries['towardj']==1, session.reason
            offer('release')
            await finish()
            assert session.phase=='ready' and not control._fault
            assert window.native_entries['stop_move']==int(field_test)
            return
        if case=='edge_tracking':
            async def hold(sweep):
                for _ in range(14):
                    offer(relative_sweep=sweep)
                    clock.advance_ms(20)
                    await asyncio.sleep(.02)
                assert not control._fault and session.phase=='executing', session.reason
            offer(relative_sweep=[0.,0.,0.])
            await control.tick()
            await hold([0.,0.,-.06])
            assert native.crossed_soft_floor and session.reason=='grasp_workspace_limit'
            at_edge=pose_from_lebai(native.kin_data['actual_tcp_pose'])
            await hold([.04,0.,-.08])
            along_edge=pose_from_lebai(native.kin_data['actual_tcp_pose'])
            assert math.dist(along_edge.p[:2],at_edge.p[:2])>.005
            await hold([.04,0.,-.065])
            inward=pose_from_lebai(native.kin_data['actual_tcp_pose'])
            assert inward.p[2]>along_edge.p[2]+.005
            offer('release')
            await finish()
            assert window.native_entries['stop_move']==int(field_test) and session.phase=='ready'
            return
        if case=='claw_audit':
            from app.api.operator_jobs import OperatorJobs
            from types import SimpleNamespace

            events = []
            responses = []

            async def record(event, _):
                events.append(event)

            async def send(message):
                responses.append(message)

            adapter._event_callback = record
            jobs = OperatorJobs(control,send)
            try:
                await jobs.gripper(SimpleNamespace(request_id='claw-release-1',value=.798))
                await jobs.join()
                await adapter._read_snapshot(read_purpose='state')
                await asyncio.sleep(0)
                assert responses[0]['accepted']
                assert [row for row in native.write_calls if row[0]=='set_claw'] == [('set_claw',30,20)]
                submit, = (row for row in events if row['kind']=='gripper_request_received')
                receipt, = (row for row in events if row['kind']=='gripper_rpc_ownership')
                assert submit['request_id'] == receipt['request_id'] == 'claw-release-1'
                assert submit['requested_opening_percent'] == pytest.approx(20.2)
                assert receipt['sdk_amplitude_percent'] == 20 and receipt['sdk_force_percent'] == 30
                assert receipt['sdk_entered_ns'] <= receipt['sdk_result_observed_ns']
                assert receipt['calls']['set_claw']['outcome'] == 'returned'
                before, = (row for row in events if row['kind']=='robot_kinematics' and row['snapshot_read_purpose']=='gripper')
                assert before['claw_feedback']['hold_on'] is None
                assert before['claw_feedback']['request_id'] is None
                state, = (row for row in events if row['kind']=='robot_kinematics' and row['snapshot_read_purpose']=='state')
                assert state['claw_feedback']==dict(request_id='claw-release-1',opening_percent=45.,hold_on=True)
                if rc:
                    message=await control.state_message()
                    assert message.claw_target==pytest.approx(.80)
                    assert message.gripper==pytest.approx(.55)
                    assert message.claw_hold_on is True and 0<=message.claw_sample_age_ms<100
                    assert window.native_entries['set_claw']==1
            finally:
                await jobs.close()
            return
        if case=='refused_claw':
            window.claw_limit=0
            with pytest.raises(RuntimeError,match='set_claw'):
                await control.command_gripper(.5)
            assert not native.write_calls and not window.native_entries['set_claw']
            assert not adapter._motion_calls.unknown_methods and adapter._latched_fault is None
            return
        if case=='websocket_pending_claw':
            from app.api.teleop_ws import _run_coupled_session
            from tests.api.test_background_teleop import MemoryWire
            from types import SimpleNamespace

            wire=MemoryWire(SimpleNamespace(control=control,latest=control.latest))
            wire.send(control.latest.snapshot().frame.model_dump(mode='json'))
            wire.send(dict(v=1,type='gripper_request',request_id='claw',value=.5))
            task=asyncio.create_task(_run_coupled_session(wire,control,set()))
            try:
                await asyncio.wait_for(claw_entered.wait(),1)
                await asyncio.sleep(.06)
                wire.send(dict(v=1,type='ping',request_id='during-claw'))
                await wire.wait(lambda m:m.get('type')=='pong' and m.get('request_id')=='during-claw',timeout=.1)
                wire.disconnect()
                await asyncio.wait_for(task,1)
                assert adapter._motion_calls.unknown_methods=={'set_claw'}
                assert [name for name,*_ in native.write_calls]==['set_claw','stop_move']
            finally:
                claw_reply.set()
                if not task.done():task.cancel()
                await asyncio.gather(task,return_exceptions=True)
            return
        if case in ('arm_still_moving','claw_encoder_step'):
            speed = .03 if case=='arm_still_moving' else .009587379924285258
            native.kin_data['actual_joint_speed'] = [speed,0.,0.,0.,0.,0.]
            if case=='arm_still_moving':
                with pytest.raises(RuntimeError,match='authority_changed'):
                    await control.command_gripper(.5)
                assert not window.native_entries['set_claw']
            else:
                await control.command_gripper(.5)
                assert window.native_entries['set_claw']==1
            assert not adapter._motion_calls.unknown_methods and not control._fault
            return
        if case in ('slow_claw','cancel_pending_claw','stop_pending_claw','exit_pending_claw'):
            from app.api.operator_jobs import OperatorJobs
            from types import SimpleNamespace

            results = []

            async def send(message):
                results.append(message)

            jobs = OperatorJobs(control,send)
            try:
                await jobs.gripper(SimpleNamespace(request_id='claw',value=.5))
                await asyncio.wait_for(claw_entered.wait(),1)
                if case=='cancel_pending_claw':
                    jobs.cancel_gripper('claw')
                await asyncio.sleep(.25)
                assert not results and not adapter._motion_calls.unknown_methods
                assert not window.native_entries['stop_move']
                if case=='stop_pending_claw':
                    from app.robots.base import BackendCommandError

                    with pytest.raises(BackendCommandError,match='stop_unverified'):
                        await asyncio.wait_for(control.disarm(),1)
                    assert window.native_entries['stop_move']==1
                    assert adapter._motion_calls.unknown_methods=={'set_claw'}
                    reads=window.entries['reads']
                    snapshot_ns=adapter._snapshot.captured_ns
                    clock.advance_ms(350)
                    for state in (await adapter.get_state(),await adapter.get_state_for_stop_completion()):
                        assert state.robot_state.value=='FAULT' and state.fault=='stop_unverified'
                        assert state.robot_sample_mono_ns==snapshot_ns
                    assert window.entries['reads']==reads and control._stop_unverified
                elif case=='exit_pending_claw':
                    await asyncio.wait_for(jobs.close(),1)
                    assert adapter._motion_calls.unknown_methods=={'set_claw'}
                    assert adapter._latched_fault=='stop_unverified'
                    assert window.native_entries['set_claw']==1 and not results
                else:
                    claw_reply.set()
                    await asyncio.wait_for(jobs.join(),1)
                    assert len(results)==1 and results[0]['accepted'] is (case=='slow_claw')
                    assert not adapter._motion_calls.unknown_methods and not control._fault
                    assert window.native_entries['set_claw']==1 and not window.native_entries['stop_move']
            finally:
                claw_reply.set()
                await jobs.close()
            return
        offer(grasp_pose='top')
        await control.tick()
        if case!='full_sequence':
            await finish()
            if case=='outside_switch_area' and rc:
                assert session.grasp_pose=='top' and session.phase=='ready'
                assert window.native_entries['movel']==1
                assert math.dist(pose_from_lebai(native.kin_data['actual_tcp_pose']).p,model.forward(initial)[0])<.0005
                return
            assert session.grasp_pose=='side'
            if case=='outside_switch_area':
                assert session.phase=='ready' and session.reason=='grasp_switch_return_to_side_zone'
                assert not native.write_calls
            elif case=='unknown_movel':
                assert window.native_entries['movel']==1 and 'movel' in adapter._motion_calls.unknown_methods
                assert adapter._latched_fault=='stop_unverified'
            else:
                assert window.native_entries['movel']==1
                assert session.reason=='grasp_switch_feedback_left_validated_path'
            return
        await finish()
        assert session.grasp_pose=='top' and session.phase=='ready', (
            session.phase,session.reason,control._fault,adapter._motion_calls.last,adapter._snapshot_calls.last)
        pos = pose_from_lebai(native.kin_data['actual_tcp_pose'])
        assert Rotation.from_quat(pos.q).apply([0,0,1])[2] < -.99999
        assert math.dist(pos.p,center)<1e-8
        await control.command_gripper(.75)
        assert window.native_entries['set_claw']==1
        assert native.write_calls[-1][0]=='set_claw'
        assert native.write_calls[-1][1]<=30

        trigger=.8
        offer(relative_sweep=[0,0,0],spin=1)
        await control.tick()
        await wait_for(lambda: window.native_entries['towardj']==1)
        with pytest.raises(RuntimeError,match='position_busy'):
            await control.command_gripper(.5)
        trigger=0.
        offer('release')
        await finish()
        spun = pose_from_lebai(native.kin_data['actual_tcp_pose'])
        assert math.dist(spun.p,pos.p)<1e-8 and session.tool_roll>0.
        assert native.write_calls[-1][2:]==(.2,.05,0.,0.)
        if rc:
            assert control._position_status_message().bidirectional_spin
            left_trigger=.8
            offer(relative_sweep=[0,0,0],spin=-1)
            await control.tick()
            await wait_for(lambda: window.native_entries['towardj']==2)
            left_trigger=0.
            offer('release')
            await finish()
            returned=pose_from_lebai(native.kin_data['actual_tcp_pose'])
            assert math.dist(returned.p,pos.p)<.0005
            assert abs(session.tool_roll)<.001
        old_session=session
        control._install_position_session()
        session=control.finite_position_session
        session.inherit_grasp_after_verified_stop(old_session)
        assert session.grasp_pose=='top' and session.tool_roll==pytest.approx(old_session.tool_roll)

        offer(relative_sweep=[0,0,0])
        offer(relative_sweep=[0.,0.,.005])
        await control.tick()
        await wait_for(lambda: window.native_entries['towardj']==(3 if rc else 2))
        offer('release')
        await finish()
        assert pose_from_lebai(native.kin_data['actual_tcp_pose']).p[2] > spun.p[2]+.004
        await control.command_gripper(.20)
        assert window.native_entries['set_claw']==2
        offer(grasp_pose='side')
        await control.tick()
        await finish()
        assert session.grasp_pose=='side' and session.tool_roll==0., (session.phase,session.reason,control._fault)
        side_tcp=pose_from_lebai(native.kin_data['actual_tcp_pose'])
        side_axes=Rotation.from_quat(side_tcp.q)
        assert abs(side_axes.apply([0,0,1])[2])<1e-5
        assert abs(side_axes.apply([0,1,0])[2])<1e-5
        assert window.native_entries['movel']==2 and not control._fault
        assert not adapter._motion_calls.unknown_methods
    finally:
        sweep_reply.set()
        if case=='sweep_missing_reply' and adapter._motion_calls.unknown_methods=={'towardj'}:
            from app.robots.base import BackendCommandError
            with pytest.raises(BackendCommandError, match='stop_unverified'):
                await adapter.disconnect()
        else:
            await adapter.disconnect()
