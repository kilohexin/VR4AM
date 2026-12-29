"""Build the independent V1.1 J1 sprint evaluation package. No SDK import or connection."""
from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import mkdtemp

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.check_ar60_release import manifest_for,check,release_id

FROZEN_ID='6fa0e599e87c340195bc9f0f8ab5be1588772bee4771a979127780d761dd7015'
PROFILE='v11-step-fixed-200-050'
LUA_ASSETS=('scripts/docker_pvat_live.lua','scripts/docker_pose_live.lua',
            'scripts/vr_pose_mailbox.lua','scripts/vr_pose_tracker.lua','scripts/vr_pose_path.lua')
UI_SCRIPT='index-CNSr3ql7.js'
UI_SHA='97530119872020aee0ffd4f6aa463e81002208427cda7f3eb741601ca29c17a1'
MODULES=('direct_docker','direct_follow','field_session','field_input','field_identity','field_idle','field_recovery','field_rejoin','field_glide','v11_brake','chase200','glide','staged_chase','coast','follow')


def change(source,old,new):
    if source.count(old)!=1:
        raise ValueError('unexpected_source:'+old)
    return source.replace(old,new)


def readonly_guard(code):
    # Keep the helper inside the existing hashed entry, not an unbound import.
    helper=(ROOT/'scripts/v11_readonly_guard.py').read_text(encoding='utf8')
    code=change(code,'def runtime_hashes():',helper+'\n\ndef runtime_hashes(locked=None):')
    marker='    return {p.relative_to(ROOT).as_posix(): sha(p) for p in paths}'
    code=change(code,marker,'    if locked is not None:\n        return locked_hashes(paths, locked)\n'+marker)
    code=change(code,'def check(plan, *, approved, expected_hash, expires, confirm):',
                'def check(plan, *, approved, expected_hash, expires, confirm, locked=None):')
    code=change(code,"or runtime_hashes() != plan['runtime_hashes']","or runtime_hashes(locked) != plan['runtime_hashes']")
    marker='        check(plan, approved=approved, expected_hash=expected_hash, expires=expires, confirm=confirm)'
    code=change(code,'    def admit():','    locked = None\n    def admit():')
    code=change(code,marker,marker[:-1]+', locked=locked)')
    marker="        await collect(plan['settings'], admitted_factory, admit, report)"
    return change(code,marker,"""        start = monotonic_ns()
        with locked_runtime(ROOT, plan) as locked:
            await collect(plan['settings'], admitted_factory, admit, report)
            if report['complete'] and locked is not None:
                # Include the final full rehash in the original total budget.
                report.update(complete=False, jacobian_collected=False)
                locked = None
                try:
                    admit()
                    if monotonic_ns() - start >= preview(plan)['total_budget_ms'] * 1_000_000:
                        raise ValueError('survey_budget_expired')
                except Exception as exc:
                    report.update(error='final_verification_failed', error_type=type(exc).__name__)
                    raise
                report.update(complete=True, jacobian_collected=True)""")


def direct_control(code):
    """Build-time adapters, applied to the hash-checked release only."""
    marker="            if phase=='fault' and self._fault is None:"
    code=change(code,marker,"""            if (phase=='draining' and getattr(session,'release_pending',False)
                    and not session.busy and not self._fault):
                await self._pause_sweep_for_release(session, boundary=False, released=True)
                return
"""+marker)
    code=change(code,'_pause_sweep_for_release(self, session, *, boundary: bool)',
                '_pause_sweep_for_release(self, session, *, boundary: bool, released=False)')
    code=change(code,'stop_reason = StopReason.FAULT if boundary else StopReason.STALE',
                'stop_reason = StopReason.GRIP_RELEASED if released else (StopReason.FAULT if boundary else StopReason.STALE)')
    code=change(code,'                self.finite_position_session.require_gap_release(session.headset_session,',
                """                if released:
                    return  # Already received the release. Fresh generation requires a new zero.
                self.finite_position_session.require_gap_release(session.headset_session,""")
    code=change(code,"or getattr(self.finite_position_session,'boundary_pause',False))",
                """or getattr(self.finite_position_session,'boundary_pause',False)
                     or getattr(self.finite_position_session,'release_pending',False))""")
    code=change(code,'                if not session.busy and (boundary or input_gap):',"""                lost=(getattr(session,'fixed_origin',False) and reason in (
                    'position_input_unavailable','position_headset_input_unavailable','position_input_expired')
                    and not input_gap)
                if not session.busy and lost:
                    await self._pause_sweep_for_release(session,boundary=False,lost=True)
                elif not session.busy and (boundary or input_gap):""")
    code=change(code,'*, boundary: bool, released=False)', '*, boundary: bool, released=False, lost=False)')
    code=change(code,'            self.backend.position_busy = False\n            if boundary:',"""            self.backend.position_busy = False
            if lost:
                # A missing tracking stream cannot grant a new Grip. Require
                # fresh operator unlock and preparation after confirmed rest.
                await self._require_preparation_after_verified_stop(reason='position_input_expired')
                return
            if boundary:""")
    marker="        if self._explicit_gripper_current is not None:\n            raise RuntimeError('gripper_command_busy')"
    code=change(code,marker,"""        if self._grip_stop_in_progress or getattr(self.finite_position_session,'release_pending',False):
            raise RuntimeError('position_busy')
"""+marker)
    marker='    async def _stop_backend(self, reason: StopReason) -> bool:'
    code=change(code,marker,marker+"""
        # B, release and disconnect can arrive together. Revoke synchronously,
        # then join the same owned RPC + verification, even if a waiter leaves.
        task = getattr(self, '_shared_grip_stop', None)
        if task is not None and not task.done():
            return await asyncio.shield(task)
        if (getattr(self.backend,'ar60_enabled',False) is not True
                and not getattr(self.backend,'direct_docker',False)):
            return await self._stop_owned(reason)
        self._advance_control_generation()
        task=self._shared_grip_stop=asyncio.create_task(self._stop_owned(reason, revoked=True))
        try:
            return await asyncio.shield(task)
        except asyncio.CancelledError:
            # Do not release the owner while verification is still running.
            await asyncio.shield(task)
            raise

    async def _stop_owned(self, reason, *, revoked=False) -> bool:
        if not revoked:""")
    return change(code,'        if not revoked:\n        self._advance_control_generation()',
                 '        if not revoked:\n            self._advance_control_generation()')


def build(parent):
    original=manifest_for(ROOT)
    if release_id(original)!=FROZEN_ID or check(ROOT,True)[1]:
        raise ValueError('frozen_release_changed')
    stage=Path(mkdtemp(prefix='field200-',dir=parent))
    manifest={}
    def add(name,data):
        if name.endswith('.py'):
            compile(data,name,'exec')
        path=stage/name
        path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('xb') as out:
            out.write(data)
        manifest[name]=sha256(data).hexdigest()
    for name,digest in original.items():
        data=(ROOT/name).read_bytes()
        if sha256(data).hexdigest()!=digest:
            raise ValueError('frozen_copy_changed')
        if name=='web/dist/assets/index-BkeMLYme.js':
            # Isolated build, never replace the approved V1.0 dist on disk.
            name='web/dist/assets/'+UI_SCRIPT
            data=(ROOT/'web/.tmp/v11-field-ui/assets'/UI_SCRIPT).read_bytes()
            if sha256(data).hexdigest()!=UI_SHA:
                raise ValueError('field_input_bundle_changed')
        if name=='web/dist/index.html':
            data=change(data.decode(),'index-BkeMLYme.js',UI_SCRIPT).encode()
            if data!=(ROOT/'web/.tmp/v11-field-ui/index.html').read_bytes():
                raise ValueError('field_layout_changed')
        if name=='backend/app/api/teleop_ws.py':
            code=data.decode().replace('\r\n','\n')
            marker='        if isinstance(result, (asyncio.CancelledError, WebSocketDisconnect)):'
            code=change(code,marker,"""        if getattr(app_state,'operator_run',None) is not None:
            from app.v11.field_rejoin import closed_transport
            if closed_transport(websocket,result):
                continue
"""+marker)
            marker='                            session_trace.mark("disconnect_started")'
            code=change(code,marker,"""                            if run is not None:
                                run.begin_close()
"""+marker)
            code=change(code,'    await websocket.accept()\n    reset_reconnect',
                        """    run = getattr(app.state, 'operator_run', None)
    if run is None:
        await websocket.accept()
    else:
        await run.wait_previous(websocket)
    reset_reconnect""")
            marker="        message='后端故障已锁存，已停止自动重连；请查看诊断，恢复后刷新页面。'"
            code=change(code,marker,"""        if run is not None:
            await websocket.accept()
"""+marker)
            marker='        if owns_connection:\n            app.state.teleop_owner = owner_token'
            code=change(code,marker,"""        if owns_connection and run is not None:
            if not await run.accept_browser(websocket, control):
                await websocket.close(code=1008, reason='operator_run_unavailable')
                return
            if run.is_set():
                await websocket.close(code=4410, reason='operator_run_ended')
                return
"""+marker)
            code=change(code,'    if not owns_connection:\n        if retired:',
                        """    if not owns_connection:
        if run is not None:
            await websocket.accept()
        if retired:""")
            code=change(code,'if session_ended is not None:session_ended.set()',
                        """if run is not None:
                                run.finish_owner(control, session_error, cleanup_error)
                            elif session_ended is not None:session_ended.set()""")
            data=code.encode()
        if name=='backend/app/api/sweep_settings.py':
            marker='        view=sweep_settings()'
            data=change(data.decode(),marker,"""        run = getattr(app.state, 'operator_run', None)
        if run is not None and not run.allows_browser(request):
            raise HTTPException(403, 'operator_browser_required')
"""+marker).encode()
        if name=='backend/app/control/ar60.py':
            # Share only geometry and planning. Each transport must still go
            # through its own exact adapter type and admission checks.
            code=change(data.decode().replace('\r\n','\n'),
                        'class RealSweep60Session(RealTowardJSweepSession):','class SweepGeometry:')
            guard="""        if getattr(adapter,'ar60_enabled',False) is not True or not adapter.position_real_grasp_controls:
            raise ValueError('ar60_profile_required')"""
            code=change(code,guard,'')
            data=(code+"""

class RealSweep60Session(SweepGeometry, RealTowardJSweepSession):
    def __init__(self, adapter, *args, **kwargs):
"""+guard+"""
        super().__init__(adapter,*args,**kwargs)
""").encode()
        if name=='backend/app/control/ar60_smooth.py':
            data=(change(data.decode(),'class SmoothSweepSession(RealSweep60Session):',
                         'class SmoothGeometry:')+"""

class SmoothSweepSession(SmoothGeometry, RealSweep60Session):
    pass
""").encode()
        if name=='backend/app/control/robot_control.py':
            code=change(data.decode().replace('\r\n','\n'),'from app.control.ar60_smooth import SmoothSweepSession',
                        'from app.v11.field_session import DirectFieldSession as SmoothSweepSession')
            code=direct_control(code)
            code=change(code,'        options={}',"""        options={}
        if getattr(self.backend,'direct_docker',False) is True:
            from app.v11.direct_docker import DirectDockerSession
            session_type=DirectDockerSession
            options['heartbeat']=self.latest.snapshot""")
            tick='    async def _tick_frame(self) -> None:'
            marker='        read_for_stop = continuous_sweep and self._pending_stop_completion'
            code=change(code,marker,marker+"""
        # A latched stop cannot be resolved by display polling. Preserve the
        # latch and let the ordinary reader reuse only an identical FINISHED ID.
        if self._stop_unverified and getattr(self.backend,'ar60_enabled',False) is True:
            read_for_stop = False""")
            code=change(code,tick,tick+'\n        from app.v11.field_idle import locked_before_first_action, waiting_for_second_a')
            code=change(code,'self._preparation_unlock=(episode,self.latest.grip_release_count)',
                        'self._preparation_unlock=(episode,self.latest.grip_release_count,self.latest.return_interruptions)')
            code=change(code,'grant is not None and grant[1]==self.latest.grip_release_count',
                        'grant is not None and grant[1:]==(self.latest.grip_release_count,self.latest.return_interruptions)')
            marker="            real_idle=getattr(self.backend,'real_sweep_idle_after_confirmed_stop',None)"
            code=change(code,marker,"""            if waiting_for_second_a(self,received,age_ms):
                return
            if locked_before_first_action(self):
                if self.machine.mode is TeleopMode.READY or self._last_frame_id is not None:
                    self.machine.disarm()
                    self._last_frame_id=None
                    self._advance_control_generation()
                    if not await self._record_critical('field_locked_input_expired',{'actuator_writes':0}):
                        self._latch_recording_fault()
                return
"""+marker)
            marker='                and received.frame.session_id != self._last_frame_id[0]\n            ):'
            code=change(code,marker,marker+'\n                locked_handoff=locked_before_first_action(self)')
            data=change(code,'if not disconnect_stop_completed:',
                        'if not disconnect_stop_completed and not locked_handoff:').encode()
        if name=='backend/app/control/real_arm_sweep.py':
            marker='        roll = self.wrist_roll(point,orientation)'
            code=change(data.decode(),marker,marker+"""
        from app.v11.field_recovery import RECOVERY_RAD
        limit = (RECOVERY_RAD if gap and (previous.short_input_gap or getattr(previous,'release_pending',False))
                 and hasattr(self,'_correcting_gap') else ARRIVAL_RAD)""")
            code=change(code,'point,roll=roll))>ARRIVAL_RAD):','point,roll=roll))>limit):')
            heartbeat=code[code.index('    def _headset_age(self):'):code.index('    def near_box_excursion(self, sample):')]
            code=change(code,heartbeat,'')
            data=change(code,'class RealTowardJSweepSession(GraspTrackingSession):',
                        'class SweepHeartbeat:\n'+heartbeat+'\nclass RealTowardJSweepSession(SweepHeartbeat, GraspTrackingSession):').encode()
        if name=='backend/app/control/docker_grasp_session.py':
            code=change(data.decode(),'start.actual_tcp.p)) > ARRIVAL_RAD:',
                        "start.actual_tcp.p)) > (self._start_limit(intent) if hasattr(self,'_start_limit') else ARRIVAL_RAD):")
            code=change(code,'and self._motion_intent_current(current),',
                        """and (self.step_current(current, sample, goal.p, timing)
                                 if sweep and not wrist and hasattr(self,'step_current')
                                 else self._motion_intent_current(current)),""")
            marker='                            command = self.next_command(workspace, aim, orientation, sample)'
            code=change(code.replace('\r\n','\n'),'                current = self.gate.latest',
                        """                if sweep and not wrist and hasattr(self,'synchronize_grip'):
                    await self.synchronize_grip()
                    if self.tracking and not self.grip_slot_ready(sample):
                        await asyncio.sleep(.005)
                        continue
                    now = self.clock()
                current = self.gate.latest""")
            code=change(code.replace('\r\n','\n'),'                        else:\n'+marker,
                        """                        elif hasattr(self, 'plan_at_slot'):
                            command = await self.plan_at_slot(workspace, aim, orientation, sample, last_dispatch)
                        elif hasattr(self, 'next_command_at_slot'):
                            command = self.next_command_at_slot(workspace, aim, orientation, sample, last_dispatch)
                        else:
"""+marker)
            code=change(code,'                await self.follow(intent, start)',"""                await self.follow(intent, start)
                if getattr(self,'release_pending',False):
                    return""")
            code=change(code,'            await self.settle(target, timeout=5., goal_joints=target_joints)',"""            if hasattr(self,'handoff_release') and self.handoff_release(initial):
                return
            await self.settle(target, timeout=5., goal_joints=target_joints)""")
            code=change(code,'                    goal_position = workspace.advance(goal_position, previous_input, value)',"""                    if sweep and not wrist and getattr(self,'fixed_origin',False):
                        planner = getattr(self, '_glide', None)
                        anchor, origin_input = (planner.endpoint.edge if planner else None) or (tuple(start.actual_tcp.p), (0.,)*3)
                        goal_position = workspace.advance(anchor, origin_input, value)
                    else:
                        goal_position = workspace.advance(goal_position, previous_input, value)""")
            marker='        for p, orientation in poses:'
            code=change(code,marker,"""        correcting = sweep and getattr(self,'_correcting_gap',False)
        errors = [] if correcting else None
"""+marker)
            code=change(code,'if not workspace.contains_feedback(p) or angle(orientation, expected) > ARRIVAL_RAD:',
                        """if not workspace.contains_feedback(p):
                return None
            error = angle(orientation, expected)
            if correcting:
                errors.append(error)
            elif error > ARRIVAL_RAD:
                return None
        if correcting:
            from app.v11.field_recovery import correction_path_ok
            if not correction_path_ok(errors, ARRIVAL_RAD):""")
            data=code.encode()
        if name=='backend/app/robots/lebai_stop_transaction.py':
            # Observe latency without abandoning or resending an owned call.
            marker='                await asyncio.wait_for(asyncio.shield(self.task), remaining)'
            data=change(data.decode(),marker,"""                if self.method=='stop_move' and self.deadline_ns-self.started_ns==3_000_000_000:
                    soft=max(0.,self.deadline-2.-asyncio.get_running_loop().time())
                    done,_=await asyncio.wait({self.task},timeout=min(remaining,soft))
                    if not done:
                        self.emit(dict(kind='stop_receipt_pending',episode_id=self.episode_id,
                                       request_id=self.request_id,method=self.method))
                    remaining=min(self.deadline-asyncio.get_running_loop().time(),
                                  (self.deadline_ns-self.clock())/1e9)
                    if remaining<=0:
                        raise TimeoutError
"""+marker).encode()
        if name=='backend/app/robots/finite_position_docker.py':
            # Match the field adapter for the isolated direct-chain simulation.
            # A terminal task ID never supplies position, speed or stop evidence.
            marker='        key=self._docker_task_key(motion_id)\n        pose_display='
            code=change(data.decode().replace('\r\n','\n'),marker,"""        key=self._docker_task_key(motion_id)
        if getattr(self,'direct_docker',False) is True:
            def current():
                return (self._docker_native and self._docker_test_container
                        and self._docker_admission and self._docker_admission.get('port')==13030
                        and self.position_arm_sweep_vr and client is self._client
                        and self._docker_same_task(key,self._docker_task_key(motion_id))
                        and not self._latched_fault and not self.position_aborted
                        and not self._snapshot_calls.closed and not self._snapshot_calls.unknown_methods
                        and not self._motion_calls.unknown_methods)
            if (read_purpose in ('state','position_progress') and current()
                    and self._docker_same_task(self._docker_finished_task,key)):
                return 'FINISHED'
            self._docker_finished_task=None
            state=await super()._read_retained_task_state(client,motion_id,latencies,deadline_ns,read_purpose)
            if current() and isinstance(state,str) and state.strip().upper()=='FINISHED':
                self._docker_finished_task=key
            return state
        pose_display=""")
            marker='    def _docker_task_key(self,motion_id):'
            data=change(code,marker,"""    def _begin_motion_epoch(self):
        if getattr(self,'direct_docker',False) is True:
            self._docker_finished_task=None
        super()._begin_motion_epoch()

"""+marker).encode()
        if name=='backend/app/robots/finite_position_web.py':
            marker='        state=await super()._read_retained_task_state(client,motion_id,latencies,deadline_ns,read_purpose)'
            code=change(data.decode(),marker,"""        # This is the RPC budget, not a new capture time or stop deadline.
        from app.v11.field_recovery import INDEPENDENT_READS, TASK_BUDGET_NS
        if read_purpose in INDEPENDENT_READS and getattr(self,'ar60_enabled',False) is True:
            deadline_ns=self._clock()+TASK_BUDGET_NS
        # A page poll must not start a last-moment task query in front
        # of stop verification. None retains the raw running ID as unresolved.
        if (read_purpose=='state' and not owner.unknown_methods and not owner.closed
                and client is self._client and (self._stop_lock.locked()
                or 0 < deadline_ns-self._clock() < INPUT_NS)):
            return None
"""+marker)
            code=change(code,'CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S = 1.0','CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S = 3.0')
            code=change(code,'CONTINUOUS_SWEEP_STOP_CLEANUP_GRACE_S = 2','CONTINUOUS_SWEEP_STOP_CLEANUP_GRACE_S = 5')
            marker='            self._stop_rpc_timeout_s=CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S'
            code=change(code,marker,marker+'\n            self._stop_verification_ns=OPERATOR_RETURN_STOP_VERIFICATION_NS')
            data=change(code,'self._stop_verification_ns=super()._stop_verification_ns',
                        'self._stop_verification_ns=(OPERATOR_RETURN_STOP_VERIFICATION_NS if self.position_real_continuous_sweep or getattr(self,"direct_docker",False) else super()._stop_verification_ns)').encode()
        if name=='scripts/run_ar60_smooth.py':
            name='scripts/run_v11_field.py'
            data=change(data.decode(),'AR60 spatial smooth','V1.1 J1 sprint 200 mm').encode()
        if name in ('scripts/real_robot_readonly_kinematics.py','scripts/real_robot_native_jog_window.py'):
            # Preserve repository_venv_required and bind the isolated launcher
            # and its local third-party dependency path in both runtime checks.
            code=data.decode()
            split=code.index('    return {',code.index('def runtime_hashes():'))
            code=code[:split]+"""    paths += [ROOT/'.venv'/part for part in
              ('pyvenv.cfg','Scripts/python.exe','Lib/site-packages/field_deps.pth')]
"""+code[split:]
            if name=='scripts/real_robot_readonly_kinematics.py':
                code=readonly_guard(code)
            else:
                # The motion preview and its pre-connect check must hash every
                # packaged script. Keep the read-only survey identity unchanged.
                code=code[:split]+f"    paths += [ROOT/name for name in {LUA_ASSETS!r}]\n"+code[split:]
            data=code.encode()
        if name=='scripts/run_finite_position_web.py':
            code=data.decode().replace('dynamic_60_survey_current','v11_survey_current')
            code=change(code,'if single.metadata(bound_paths)!=before:raise',
                        'from app.v11.field_identity import scan_metadata\n        if scan_metadata(bound_paths,single.metadata)!=before:raise')
            code=code.replace('new_ar60_readonly_required','new_v11_readonly_required')
            for old,new in [
                ('from app.control.ar60_smooth import PROFILE',
                 'from app.v11.field_session import DirectFieldSession as FieldGlideSession\nPROFILE=FieldGlideSession.lead_profile'),
                ("source='scripts/run_ar60_smooth.py'","source='scripts/run_v11_field.py'"),
                ("normal_release=('finish_last_accepted_target_no_next_target'",
                 "normal_release=('grip_single_stop_verify_before_new_zero'"),
                ("normal_release='finish_last_accepted_target_no_next_target'",
                 "normal_release='grip_single_stop_verify_before_new_zero'"),
                ('side_lead_mm=round(1000*FAST)','side_lead_mm=200,connection_task_timeout_ms=1000,stop_task_timeout_ms=1000,gap_recovery_deg=3'),
                ('CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S*1000),300,500]',
                 'CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S*1000),300,1000]'),
                ("'plan_period_ms':100,'kinematics_subscription':False",
                 "'plan_period_ms':100,'stop_verification_ms':1000,'kinematics_subscription':False"),
                ("'side_lead_mm':60","'side_lead_mm':200,'extended_j1_limit_rad':FieldGlideSession.planner_class.j1_limit_rad"),
                ('extended_j1_limit_rad=JOINT_ONE_BOUND','extended_j1_limit_rad=FieldGlideSession.planner_class.j1_limit_rad'),
                ("reverse_policy='single_brake_anchor_while_grip_held'",
                 "reverse_policy='fixed_origin_step_brake',pair_wait_ms=180,pair_drain_ms=60,release_policy='single_verified_stop',stop_pending_ms=1000"),
                ("confirmation=OPERATOR_RETURN_CONFIRM","confirmation=OPERATOR_RETURN_CONFIRM+'_V11_J1_SPRINT_200_050_REJOIN'"),
                ('PROFILE=FieldGlideSession.lead_profile',
                 'PROFILE=FieldGlideSession.lead_profile\nfrom app.v11.field_rejoin import OperatorRun, POLICY, watch_console'),
                ("max_control_sessions=1,session_end='owner_disconnect_with_existing_stop_cleanup',",
                 """max_control_sessions=1,session_end='operator_end_or_unverified_cleanup',
            browser_rejoin='same_browser_after_verified_disconnect',max_browser_owners_at_once=1,
            automatic_browser_reconnect=False,"""),
                ('app.state.real_control_session_ended=asyncio.Event()',
                 'app.state.real_control_session_ended=app.state.operator_run=OperatorRun(window)'),
                ('session_owned=app.state.teleop_owner is not None,',
                 'browser_rejoin=POLICY,session_owned=app.state.teleop_owner is not None,'),
                ('    try:report=await run_server_window(server,window,',
                 '    watch_console(app.state.operator_run)\n    try:report=await run_server_window(server,window,'),
                ('        report.update(native_entries=',"""        report.update(browser_releases=app.state.operator_run.releases,
            owner_cleanup_failed=app.state.operator_run.failed)
        report.update(native_entries="""),
                ('args=cli.parse_args(argv)',"""args=cli.parse_args(argv)
    if not ar60 or args.record_kinematics:
        cli.error('V1.1 field profile only, subscriptions disabled')""")]:
                code=change(code,old,new)
            data=code.encode()
        if name=='web/scripts/ar60Proxy.mjs':
            code=change(data.decode(),"id.lead_profile==='ar60-spatial-smooth-v1' && id.side_lead_mm===60",
                        f"id.lead_profile==='{PROFILE}' && id.side_lead_mm===200 && id.extended_j1_limit_rad===0.5 && id.stop_verification_ms===1000")
            code=change(code,'if(live){',"""if(live){
  // Parent loss must not leave a stale 8446 proxy for the next run.
  if (!process.stdin.isTTY) {
    process.stdin.once('end',()=>process.exit(0));
    process.stdin.resume();
  }""")
            data=code.replace('AR60 网页','V1.1 网页').encode()
        add(name,data)
    # The Docker adapter pins these files even when all Lua modes are off.
    for name in (*LUA_ASSETS,
                 'config/default.yaml','config/fake-lebai.yaml','config/lm3_visual_kinematics_v1.json',
                 '.venv/Scripts/python.exe','.venv/pyvenv.cfg'):
        add(name,(ROOT/name).read_bytes())
    add('.venv/Lib/site-packages/field_deps.pth',(str(ROOT/'.venv/Lib/site-packages')+'\n').encode())
    add('backend/app/v11/__init__.py',b'')
    for mod in MODULES:
        code=(ROOT/f'backend/candidates/{mod}.py').read_text(encoding='utf8')
        if mod=='field_input':
            # Preserve the exact trailing newline of the 2fb74db8b14c package.
            code=code.rstrip('\n')+'\n\n'
        code=code.replace('from candidates.','from app.v11.')
        if mod=='field_session' and PROFILE not in code:
            raise ValueError('field_profile_changed')
        compile(code,mod,'exec')
        add(f'backend/app/v11/{mod}.py',code.encode())
    (stage/'docs').mkdir()
    (stage/'docs/ar60-release.json').write_text(json.dumps(manifest,sort_keys=True,indent=2),encoding='utf8')
    if check(stage,True)[1] or release_id(manifest)==FROZEN_ID:
        raise ValueError('invalid_staged_package')
    return stage


def install(parent, expected):
    """Restore the pinned package only. Never overwrite a run or its evidence."""
    if len(expected)!=64 or any(c not in '0123456789abcdef' for c in expected):
        raise ValueError('invalid_field_release')
    dest=parent/('field200-'+expected[:12])
    if parent.resolve()!=parent.absolute() or dest.resolve()!=dest.absolute():
        raise ValueError('unexpected_install_path')
    if not dest.exists():
        stage=build(parent)
        if (stage.resolve().parent!=parent or not stage.name.startswith('field200-')
                or release_id(manifest_for(stage))!=expected):
            raise ValueError('field_build_not_pinned')
        stage.rename(dest)
    if release_id(manifest_for(dest))!=expected or check(dest,True)[1]:
        raise ValueError('field_install_changed')
    return dest


if __name__=='__main__':
    parent=ROOT/'web/.tmp'
    parent.mkdir(exist_ok=True)
    if parent.resolve()!=parent:
        raise ValueError('unexpected_target')
    stage=build(parent)
    print(json.dumps(dict(package=stage.relative_to(ROOT).as_posix(),profile=PROFILE,
                          release=release_id(manifest_for(stage)),approved=False,
                          sdk_loaded='lebai_sdk' in sys.modules,subscription=False)))
