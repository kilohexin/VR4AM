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
PROFILE='v11-glide-j1-sprint-050'
UI_SCRIPT='index-CNSr3ql7.js'
UI_SHA='97530119872020aee0ffd4f6aa463e81002208427cda7f3eb741601ca29c17a1'
MODULES=('field_session','field_idle','field_recovery','field_rejoin','field_glide','v11_brake','chase200','glide','staged_chase','coast','follow')


def change(source,old,new):
    if source.count(old)!=1:
        raise ValueError('unexpected_source:'+old)
    return source.replace(old,new)


def build(parent):
    original=manifest_for(ROOT)
    if release_id(original)!=FROZEN_ID or check(ROOT,True)[1]:
        raise ValueError('frozen_release_changed')
    stage=Path(mkdtemp(prefix='field200-',dir=parent))
    manifest={}
    def add(name,data):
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
        if name=='backend/app/control/robot_control.py':
            code=change(data.decode().replace('\r\n','\n'),'from app.control.ar60_smooth import SmoothSweepSession',
                        'from app.v11.field_session import FieldGlideSession as SmoothSweepSession')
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
        limit = (RECOVERY_RAD if gap and previous.short_input_gap
                 and hasattr(self,'_correcting_gap') else ARRIVAL_RAD)""")
            data=change(code,'point,roll=roll))>ARRIVAL_RAD):','point,roll=roll))>limit):').encode()
        if name=='backend/app/control/docker_grasp_session.py':
            code=change(data.decode(),'start.actual_tcp.p)) > ARRIVAL_RAD:',
                        "start.actual_tcp.p)) > (self._start_limit(intent) if hasattr(self,'_start_limit') else ARRIVAL_RAD):")
            marker='                            command = self.next_command(workspace, aim, orientation, sample)'
            code=change(code.replace('\r\n','\n'),'                        else:\n'+marker,
                        """                        elif hasattr(self, 'next_command_at_slot'):
                            command = self.next_command_at_slot(workspace, aim, orientation, sample, last_dispatch)
                        else:
"""+marker)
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
            marker='            self._stop_rpc_timeout_s=CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S'
            code=change(code,marker,marker+'\n            self._stop_verification_ns=OPERATOR_RETURN_STOP_VERIFICATION_NS')
            data=change(code,'self._stop_verification_ns=super()._stop_verification_ns',
                        'self._stop_verification_ns=(OPERATOR_RETURN_STOP_VERIFICATION_NS if self.position_real_continuous_sweep else super()._stop_verification_ns)').encode()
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
            data=code.encode()
        if name=='scripts/run_finite_position_web.py':
            code=data.decode().replace('dynamic_60_survey_current','v11_survey_current')
            code=code.replace('new_ar60_readonly_required','new_v11_readonly_required')
            for old,new in [
                ('from app.control.ar60_smooth import PROFILE',
                 'from app.v11.field_session import FieldGlideSession\nPROFILE=FieldGlideSession.lead_profile'),
                ("source='scripts/run_ar60_smooth.py'","source='scripts/run_v11_field.py'"),
                ('side_lead_mm=round(1000*FAST)','side_lead_mm=200,connection_task_timeout_ms=1000,stop_task_timeout_ms=1000,gap_recovery_deg=3'),
                ('CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S*1000),300,500]',
                 'CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S*1000),300,1000]'),
                ("'plan_period_ms':100,'kinematics_subscription':False",
                 "'plan_period_ms':100,'stop_verification_ms':1000,'kinematics_subscription':False"),
                ("'side_lead_mm':60","'side_lead_mm':200,'extended_j1_limit_rad':FieldGlideSession.planner_class.j1_limit_rad"),
                ('extended_j1_limit_rad=JOINT_ONE_BOUND','extended_j1_limit_rad=FieldGlideSession.planner_class.j1_limit_rad'),
                ("reverse_policy='single_brake_anchor_while_grip_held'",
                 "reverse_policy='glide_turn_anchor',cruise_trim_max_mm=14,reverse_rebase_mm=10"),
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
    for name in ('config/default.yaml','config/lm3_visual_kinematics_v1.json',
                 '.venv/Scripts/python.exe','.venv/pyvenv.cfg'):
        add(name,(ROOT/name).read_bytes())
    add('.venv/Lib/site-packages/field_deps.pth',(str(ROOT/'.venv/Lib/site-packages')+'\n').encode())
    add('backend/app/v11/__init__.py',b'')
    for mod in MODULES:
        code=(ROOT/f'backend/candidates/{mod}.py').read_text(encoding='utf8')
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
