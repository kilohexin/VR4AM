"""Explicit real web selector; shares finite planning and original fault stops.

Construction never connects. The launcher supplies the approved scope guard;
the ordinary application and the Fake selector cannot opt in implicitly.
"""
import asyncio
from dataclasses import replace
import math
from pathlib import Path
from app.control.finite_position_types import INPUT_NS, REAL_SWEEP_ESTIMATED_DURATION_S
from app.robots.base import BackendCommandError
from app.robots.finite_position_adapter import _FinitePositionCore


CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S = 1.0
CONTINUOUS_SWEEP_STOP_CLEANUP_GRACE_S = 2
OPERATOR_RETURN_STOP_VERIFICATION_NS = 1_000_000_000
BOUND_READY_ACTUAL_TOLERANCE_RAD = .005
BOUND_READY_STABLE_DRIFT_RAD = .001
BOUND_READY_REST_SPEED_RADPS = .02


class _WebClient:
    READS=frozenset({'is_connected','get_robot_state','get_estop_reason','get_kin_data',
        'get_tcp','get_claw','get_running_motion','get_motion_state',
        'kinematics_inverse','kinematics_forward','get_velocity_factor'})

    def __init__(self,native,authorize,entry_check,claw_entry_check,*,arm_sweep=False):
        self.native=native;self.authorize=authorize;self.entry_check=entry_check
        self.claw_entry_check=claw_entry_check
        self.check_read_scope=authorize
        if arm_sweep and callable(getattr(native,'_position_guarded_movej',None)):
            # The launcher checks the full identity at the guarded SDK entry.
            self.check_read_scope=getattr(native,'_position_check_read_scope',authorize)
        self.move_entries=0;self.claw_entries=0;self.move_unknown=False;self.move_returned=True

    def __getattr__(self,name):
        if name in self.READS:return getattr(self.native,name)
        raise AttributeError(name)

    async def movej(self,*args,before_native_entry=None):
        self.check_read_scope()
        def entering():
            self.entry_check()
            if before_native_entry is not None:
                before_native_entry()
            self.move_entries+=1;self.move_returned=False
        guarded=getattr(self.native,'_position_guarded_movej',None)
        before=self.move_entries
        try:
            if callable(guarded):result=await guarded(args,entering)
            else:entering();result=await self.native.movej(*args)
            self.move_returned=True
            return result
        except BaseException:
            if self.move_entries>before:self.move_unknown=True
            raise

    async def set_claw(self,*args,before_native_entry=None):
        self.authorize()
        def entering():
            self.claw_entry_check()
            if before_native_entry is not None:
                before_native_entry()
            self.claw_entries+=1
        guarded=getattr(self.native,'_position_guarded_claw',None)
        if callable(guarded):return await guarded(args,entering)
        entering()
        return await self.native.set_claw(*args)

    async def stop_move(self):
        # Expiry/revocation never removes the original exception stop route.
        return await self.native.stop_move()

    async def move_pvat(self,*args):raise BackendCommandError('position_web_stream_disabled')
    async def stop_sys(self):raise BackendCommandError('position_web_reset_disabled')


class RealFinitePositionAdapter(_FinitePositionCore):
    position_candidate=True
    position_policy='finite_position_web'
    position_real_arm_sweep=False
    position_real_continuous_sweep=False
    position_real_grasp_controls=False

    def __init__(self,settings,*,client_factory,position_model,authorize,allow_vr=False,allow_pitch=False,
                 arm_sweep=False,continuous_sweep=False,grasp_controls=False,**kwargs):
        if type(allow_vr) is not bool:raise ValueError('position_invalid_vr_selection')
        if type(allow_pitch) is not bool:raise ValueError('position_invalid_pitch_selection')
        if type(arm_sweep) is not bool or (arm_sweep and (not allow_vr or allow_pitch)):
            raise ValueError('position_invalid_arm_sweep_selection')
        if type(continuous_sweep) is not bool or (continuous_sweep and not arm_sweep):
            raise ValueError('position_invalid_continuous_sweep_selection')
        if type(grasp_controls) is not bool or (grasp_controls and not continuous_sweep):
            raise ValueError('position_invalid_grasp_controls_selection')
        if grasp_controls and not 0<settings.gripper.max_force_percent<=30:
            raise ValueError('position_grasp_claw_force_outside_scope')
        self.position_vr_enabled=allow_vr
        self.position_pitch_enabled=allow_pitch
        self.position_real_arm_sweep=arm_sweep
        self.position_arm_sweep_vr=arm_sweep
        self.position_real_continuous_sweep=continuous_sweep
        self.position_real_grasp_controls=grasp_controls
        self.position_spin_enabled=grasp_controls
        speed_limit, acceleration_limit=.05,.2
        if continuous_sweep:
            from app.control.docker_grasp_session import SWEEP_JOINT_SPEEDS, SWEEP_MAX_ACCELERATION, SWEEP_WEB_ACCELERATIONS

            speed_limit, acceleration_limit=SWEEP_JOINT_SPEEDS[-1],SWEEP_MAX_ACCELERATION
            site_speed=settings.control.max_joint_speed_radps
            site_acceleration=settings.control.max_joint_acceleration_radps2
            self.position_arm_sweep_acceleration=min(5.,site_acceleration)
            self.position_arm_sweep_joint_speed=min(1.5,site_speed)
            self.position_arm_sweep_scale=1.
            self.sweep_accelerations=tuple(sorted({site_acceleration, self.position_arm_sweep_acceleration,
                *(value for value in SWEEP_WEB_ACCELERATIONS if value<=site_acceleration)}))
            self.sweep_joint_speeds=tuple(sorted({site_speed, self.position_arm_sweep_joint_speed,
                *(value for value in SWEEP_JOINT_SPEEDS if value<=site_speed)}))
            self.position_arm_sweep_sideways_lead_mm=18
            self.position_arm_sweep_aligned_feedback=True
            self._stop_rpc_timeout_s=CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S
            self._stop_cleanup_grace_s=CONTINUOUS_SWEEP_STOP_CLEANUP_GRACE_S
            self._recheck_confirmed_stop_after_idle_shift=True
            self._stop_blocking_motion_methods |= {'towardj', 'movej'}
            self._immediate_stop_latch_methods |= {'towardj', 'movej'}
            kwargs.setdefault('observer_wait_s',.020)
        if grasp_controls:
            self._gripper_reply_timeout_s=None
            self._stop_blocking_motion_methods |= {'movel'}
            self._immediate_stop_latch_methods |= {'movel'}
        if arm_sweep:self._position_estimated_duration_s=REAL_SWEEP_ESTIMATED_DURATION_S
        if (settings.mode!='control' or settings.ip in ('digital-twin','127.0.0.1','localhost')
                or not callable(authorize) or position_model is None
                or not 0<settings.control.max_joint_speed_radps<=speed_limit
                or not 0<settings.control.max_joint_acceleration_radps2<=acceleration_limit):
            raise ValueError('position_web_explicit_profile_required')
        self._initialize_web_core(settings,client_factory=client_factory,position_model=position_model,
            authorize=authorize,**kwargs)

    def _initialize_web_core(self,settings,*,client_factory,position_model,authorize,backend_label='LEBAI',**kwargs):
        self._web_authorize=authorize
        self._web_prepare_authorize=None
        self.sweep_prepare_entered=False
        self.sweep_return_acknowledged=False
        self._sweep_return_consumed=False
        self._sweep_return_page_fault=None
        self._bound_return_anchor=None
        self._current_return_path=None
        self._sweep_finished_task=None
        self.sweep_stop_box_excursion_m=0.
        self._sweep_display=None
        self._web_entry_plan=None;self._web_before_entry=None;self._web_on_entered=None;self._web_move_floor=0
        async def factory(ip):
            authorize()
            native=await client_factory(ip)
            if self.position_real_continuous_sweep:
                available=getattr(native,'_position_towardj_available',None)
                if not callable(available) or not available():
                    raise ValueError('position_guarded_towardj_unavailable')
            if self.position_real_grasp_controls:
                available=getattr(native,'_position_grasp_available',None)
                if not callable(available) or not available():
                    raise ValueError('position_guarded_grasp_controls_unavailable')
            return _WebClient(native,authorize,self._web_native_entry_check,self._web_claw_entry_check,
                arm_sweep=self.position_real_arm_sweep)
        super().__init__(settings,client_factory=factory,position_model=position_model,
            backend_label=backend_label,arrival_policy='coarse_grasp',**kwargs)
        self._position_sources.add(Path(__file__))
        self._position_identity=self._source_identity();self._position_metadata=self._source_metadata()
        self._finite_snapshot_wrappers=set()

    async def connect(self):
        self._web_authorize()
        return await super().connect()

    def bind_position_generation(self,generation):
        self._web_authorize()
        return super().bind_position_generation(generation)

    def _begin_motion_epoch(self):
        super()._begin_motion_epoch()
        self._stop_verification_ns=super()._stop_verification_ns
        self._sweep_finished_task=None

    def _position_health(self,binding):
        if (self._client is None or (not self.position_real_continuous_sweep
                and self.position_busy and self._position_native_entered())):self._web_authorize()
        else:self._client.check_read_scope()
        return super()._position_health(binding)

    def _web_native_entry_check(self):
        if self.position_real_continuous_sweep:
            if not self.sweep_prepare_enabled or self._web_prepare_authorize is None:
                raise BackendCommandError('position_sweep_towardj_only')
            self._web_prepare_authorize()
            if self.sweep_prepare_entered:
                raise BackendCommandError('arm_prepare_failed:return_already_entered')
            self._require_sweep_return_start()
            if not self._operator_confirmed_sweep_return:
                self._check_sweep_return_paths()
            self._web_fresh_feedback()
            return
        plan=self._web_entry_plan
        if plan is None:
            if self.position_real_arm_sweep:
                raise BackendCommandError('position_sweep_preparation_write_disabled')
            if self._web_prepare_authorize is None:raise BackendCommandError('position_web_prepare_not_owned')
            self._web_prepare_authorize()
            self._web_fresh_feedback()
            return
        self._web_before_entry()
        self._position_entry_snapshot(plan)
        from app.control.finite_position_types import INPUT_NS
        if not 0<=self._clock()-plan.start.captured_ns<INPUT_NS:
            raise ValueError('position_snapshot_expired')
        self._web_on_entered()

    async def execute_step(self,plan,**kwargs):
        if self._web_entry_plan is not None:raise BackendCommandError('position_busy')
        self._web_entry_plan=plan;self._web_before_entry=kwargs['before_entry']
        self._web_on_entered=kwargs['on_entered']
        # Reserve the gesture only at the final native boundary. Before that,
        # the same input can still be released/replaced during scope checking.
        kwargs['on_entered']=lambda:None
        self._web_move_floor=self._client.move_entries
        try:return await super().execute_step(plan,**kwargs)
        finally:self._web_entry_plan=None;self._web_before_entry=None;self._web_on_entered=None

    def _position_native_entered(self):return self._client.move_entries>self._web_move_floor

    def _position_native_unknown(self):
        return self._client.move_unknown or self._position_native_entered() and not self._client.move_returned

    def _web_claw_entry_check(self):
        self._require_gripper_authority()
        if self.position_busy:raise BackendCommandError('position_busy')
        self._web_fresh_feedback()
        if self.position_real_grasp_controls:
            from app.robots.base import GripperCommandRevoked

            sample=self._snapshot
            if (sample.robot_state.value!='IDLE' or sample.running_motion is not None
                    or not all(abs(v)<=BOUND_READY_REST_SPEED_RADPS
                               for rates in (sample.actual_qd,sample.target_qd) for v in rates)):
                raise GripperCommandRevoked('position_grasp_wait_for_arm_idle')

    async def _call_gripper_write(self,client,force,amplitude,mark_entered):
        if self.position_real_grasp_controls:
            await client.set_claw(force,amplitude,before_native_entry=mark_entered)
        else:
            await super()._call_gripper_write(client,force,amplitude,mark_entered)

    async def set_gripper_with_owned_preflight(self,value,report_preflight,*,request_id=None):
        if not self.position_real_grasp_controls:
            raise ValueError('position_sweep_claw_not_authorized')
        # One fresh captured sample serves both preflight and dispatch. It is
        # still subject to the original freshness and authority checks at write.
        await self.set_gripper(value,report_preflight=report_preflight,request_id=request_id)

    def record_gripper_request(self, request_id: str, value: float) -> None:
        if self.position_real_grasp_controls:
            self._schedule_sdk_diagnostic(dict(kind='gripper_request_received',
                request_id=request_id, requested_opening_percent=(1.-value)*100,
                received_ns=self._clock()))

    def close_gripper_receipt_owner(self):
        if self.position_real_grasp_controls:
            self._gripper_revocation_generation += 1

    def _web_fresh_feedback(self):
        from app.control.finite_position_types import INPUT_NS
        if self._snapshot is None:raise BackendCommandError('position_feedback_missing')
        if not 0<=self._clock()-self._snapshot.captured_ns<INPUT_NS:
            raise BackendCommandError('position_snapshot_expired')

    def web_idle_close_safe(self):
        """Narrow proof for page-close draining before this connection actuates."""
        return (self._web_prepare_authorize is None and not self._motion_calls.tasks
                and self._web_no_native_motion())

    def real_sweep_idle_after_confirmed_stop(self):
        transaction=self._stop_transaction
        sample=self._snapshot
        return bool(self.position_real_continuous_sweep and self._web_prepare_authorize is None
            and transaction is not None and transaction.confirmed and not transaction.unresolved
            and transaction.stable_anchor is not None and self._client is not None and sample is not None
            and not self._stop_lock.locked() and not self._gripper_active and not self._motion_calls.tasks
            and not self._pump.has_pending and sample.robot_state.value=='IDLE' and sample.estop is None
            and sample.running_motion is None and sample.raw_running_motion in (
                None,0,transaction.stable_anchor.raw_running_motion)
            and all(abs(v)<=BOUND_READY_REST_SPEED_RADPS for v in sample.actual_qd))

    async def _stop_verified(self, reason, diagnostics):
        # A page poll can own the first SDK read after the stop RPC. Its
        # excursion counts against recovery, never towards proof of rest.
        self._sweep_page_excursion_m = 0. if self.position_real_continuous_sweep else None
        try:
            await super()._stop_verified(reason, diagnostics)
        finally:
            if self.position_real_continuous_sweep:
                from app.control.real_arm_sweep import tcp_box_excursion_m

                self.sweep_stop_box_excursion_m = max(
                    (tcp_box_excursion_m(row['actual_tcp']['p'], self.settings.startup_tcp_min_m,
                                         self.settings.startup_tcp_max_m)
                     for row in diagnostics['samples']), default=0.)
                self.sweep_stop_box_excursion_m = max(self.sweep_stop_box_excursion_m,
                                                      self._sweep_page_excursion_m)
                self._sweep_page_excursion_m = None

    def sweep_prepare_idle_without_motion(self):
        # An unentered prepare task must recheck control authority before it can write.
        return self.sweep_prepare_enabled and self._web_no_native_motion()

    def _web_no_native_motion(self):
        return bool(self._client is not None and self._client.move_entries==0
            and self._client.claw_entries==0 and not self.position_busy
            and self._web_entry_plan is None
            and not self._gripper_active and not self._motion_accepted
            and not self._motion_write_stop_required and not self._latched_fault
            and not self._snapshot_calls.unknown_methods and not self._motion_calls.unknown_methods
            and self._snapshot is not None
            and self._snapshot.robot_state.value=='IDLE' and self._snapshot.running_motion is None)

    async def prepare(self,options,on_phase,*,authorize=None):
        if self.sweep_prepare_enabled:
            return await self._prepare_continuous_sweep(on_phase,authorize)
        if self.position_real_arm_sweep:
            raise BackendCommandError('position_sweep_preparation_write_disabled')
        if self._web_prepare_authorize is not None:raise BackendCommandError('position_busy')
        self._web_prepare_authorize=authorize or (lambda:None)
        try:return await super().prepare(options,on_phase,authorize=authorize)
        finally:self._web_prepare_authorize=None

    @property
    def sweep_prepare_enabled(self):
        return (self.position_real_continuous_sweep and self._client is not None
                and (getattr(self._client.native,'_position_prepare_start_q',None) is not None
                     or self._sweep_prepare_from_current))

    @property
    def _sweep_prepare_from_current(self):
        return (self._client is not None
                and getattr(self._client.native,'_position_prepare_current_target',None)
                == self.settings.teleop_ready_q)

    @property
    def _operator_confirmed_sweep_return(self):
        return (self.position_real_continuous_sweep and self._sweep_prepare_from_current
                and getattr(self._client.native, '_position_operator_confirmed_return', False) is True)

    @property
    def _sweep_return_path(self):
        return self._current_return_path or getattr(self._client.native, '_position_prepare_return_path', None)

    def _require_sweep_return_start(self):
        self._web_fresh_feedback()
        snapshot = self._snapshot
        if self._operator_confirmed_sweep_return:
            # The preparation press confirms physical clearance. Grip's TCP
            # box and Cartesian singularity guard apply only when arming Grip.
            preflight = self._preflight_from_snapshot(snapshot, allow_singular=True,
                workspace_contains=lambda _: True)
            if not preflight.ready:
                raise BackendCommandError(f'arm_prepare_failed:{preflight.reason}')
            if not self._joints_inside_limits(snapshot.target_q):
                raise BackendCommandError('arm_prepare_failed:return_target_outside_limits')
            if snapshot.motion_state not in (None,'FINISHED') or not self._sweep_return_rates_at_rest(snapshot):
                raise BackendCommandError('arm_prepare_failed:reported_motion')
            return
        path = self._sweep_return_path
        preflight = self._preflight_from_snapshot(snapshot,
            workspace_contains=None if path is None else path.contains_tcp)
        if not preflight.ready:
            raise BackendCommandError(f'arm_prepare_failed:{preflight.reason}')
        start = path.start if self._sweep_prepare_from_current and path is not None else self._client.native._position_prepare_start_q
        if any(abs(q-s)>.001 for joints in (snapshot.actual_q,snapshot.target_q)
               for q,s in zip(joints,start,strict=True)):
            raise BackendCommandError('arm_prepare_failed:return_start_changed')
        if snapshot.motion_state not in (None,'FINISHED') or not self._sweep_reports_rest(snapshot):
            raise BackendCommandError('arm_prepare_failed:reported_motion')

    def _check_sweep_return_paths(self):
        from app.control.real_arm_sweep import check_ready_return_paths

        snapshot = self._snapshot
        path = self._sweep_return_path
        if path is not None:
            if path.model_sha256 != self.position_model.model_sha256 or path.target != self.settings.teleop_ready_q:
                raise BackendCommandError('arm_prepare_failed:return_path_binding')
            self._check_bound_return_feedback(snapshot,path)
            return
        workspace = check_ready_return_paths(self.settings,self.position_model,(snapshot.actual_q,snapshot.target_q))
        self._check_sweep_return_geometry(snapshot,lambda pose: workspace.clearance(pose.p)>=0)

    def _check_bound_return_feedback(self,snapshot,path):
        if not all(path.contains_joints(q) for q in (snapshot.actual_q,snapshot.target_q)):
            raise BackendCommandError('arm_prepare_failed:return_joint_path_deviation')
        self._check_sweep_return_geometry(snapshot,path.contains_tcp)

    def _check_sweep_return_geometry(self,snapshot,contains_tcp):
        from app.robots.finite_position_plan import angle

        for joints,feedback in ((snapshot.actual_q,snapshot.actual_tcp),(snapshot.target_q,snapshot.target_tcp)):
            p,q=self.position_model.forward(joints)
            if not contains_tcp(feedback) or math.dist(p,feedback.p)>.0005 or angle(q,feedback.q)>math.radians(.25):
                raise BackendCommandError('arm_prepare_failed:return_feedback_geometry')

    async def _prepare_continuous_sweep(self,on_phase,authorize):
        from app.commissioning.ready_return import OPTIONS

        if not callable(authorize) or self.position_busy or self._web_prepare_authorize is not None:
            raise BackendCommandError('arm_prepare_failed:return_authority_unavailable')
        self.sweep_prepare_entered=False
        self.sweep_return_acknowledged=False
        self._sweep_return_page_fault=None
        self._bound_return_anchor=None
        self._web_prepare_authorize=authorize
        try:
            authorize()
            async with self._sdk_lock:
                factor = await self._timed('get_velocity_factor',self._client.get_velocity_factor,{})
            if factor != 100:
                raise BackendCommandError('arm_prepare_failed:velocity_factor_changed')
            await self._read_snapshot(read_purpose='prepare')
            authorize()
            direct = self._operator_confirmed_sweep_return
            already_ready = False
            if direct:
                if self._sweep_return_settled_feedback(self._snapshot):
                    await self._observe_operator_ready(on_phase, authorize, OPTIONS)
                    already_ready = True
            else:
                already_ready = self._confirm_sweep_ready_without_move()
            if already_ready:
                self._schedule_sdk_diagnostic(dict(kind='sweep_prepare_verified_without_move',
                    previous_return_entered=self._sweep_return_consumed))
                return
            if self._sweep_return_consumed and not direct:
                raise BackendCommandError('arm_prepare_failed:return_already_used')
            if self._sweep_prepare_from_current and not direct:
                await self._certify_current_sweep_return(authorize)
            self._require_sweep_return_start()
            bound = direct or self._sweep_return_path is not None
            options = replace(OPTIONS,position_tolerance_rad=BOUND_READY_ACTUAL_TOLERANCE_RAD if bound else .001,
                              velocity_tolerance_radps=BOUND_READY_REST_SPEED_RADPS if bound else 0.)
            anchor=await self._move_to_joint_pose(self.settings.teleop_ready_q,options,on_phase,
                failure='prepare_failed',authorize=authorize,require_finished_idle=True,
                acceleration_limit=.2,validate_progress=self._check_sweep_return_progress,
                settled_feedback=self._sweep_return_settled_feedback,
                stable_joint_drift_rad=BOUND_READY_STABLE_DRIFT_RAD if bound else None,
                use_joint_move_task_feedback=direct)
            if self._sweep_return_page_fault is not None:
                raise BackendCommandError(self._sweep_return_page_fault)
            if bound:self._bound_return_anchor=anchor
        finally:
            self.sweep_return_acknowledged=False
            self._web_prepare_authorize=None

    async def _certify_current_sweep_return(self, authorize):
        from app.control.real_arm_sweep import bind_ready_return_path

        self._web_fresh_feedback()
        start = self._snapshot.actual_q
        try:
            path = await asyncio.to_thread(bind_ready_return_path, self.settings,
                self.position_model, start, independent_progress=True)
        except ValueError as error:
            raise BackendCommandError(f'arm_prepare_failed:{error}') from error
        authorize()
        await self._read_snapshot(read_purpose='prepare')
        authorize()
        self._current_return_path = path
        self._require_sweep_return_start()
        self._check_sweep_return_paths()

    async def _observe_operator_ready(self, on_phase, authorize, options):
        self._require_sweep_return_start()
        anchor = self._snapshot
        timeout_ns = anchor.read_completed_ns + int(options.timeout_s * 1_000_000_000)
        stable_ns = int(options.stable_seconds * 1_000_000_000)
        on_phase('stabilizing')
        while self._clock() < timeout_ns:
            await self._sleep(.02)
            authorize()
            snapshot = await self._read_snapshot(read_purpose='prepare')
            authorize()
            self._require_sweep_return_start()
            if not self._sweep_return_settled_feedback(snapshot):
                raise BackendCommandError('arm_prepare_failed:bound_return_not_settled')
            if any(abs(q-a)>BOUND_READY_STABLE_DRIFT_RAD
                   for q,a in zip(snapshot.actual_q,anchor.actual_q,strict=True)):
                anchor = snapshot
            elif snapshot.captured_ns - anchor.read_completed_ns >= stable_ns:
                self._bound_return_anchor = anchor.actual_q
                return
        raise BackendCommandError('arm_prepare_failed:bound_return_not_settled')

    def _confirm_sweep_ready_without_move(self):
        self._web_fresh_feedback()
        snapshot=self._snapshot
        if not (self._preflight_from_snapshot(snapshot).ready and self._sweep_return_settled_feedback(snapshot)):
            return False
        path=self._sweep_return_path
        if path is None:
            self._check_sweep_return_geometry(snapshot,self._tcp_inside_startup_envelope)
        else:
            self._check_bound_return_feedback(snapshot,path)
        if path is not None or self._sweep_prepare_from_current:
            # Recheck this ready sample after the final arming preflight.
            self._bound_return_anchor=snapshot.actual_q
        return True

    def _check_sweep_return_progress(self,snapshot,motion_id):
        if self._sweep_return_page_fault is not None:
            raise BackendCommandError(self._sweep_return_page_fault)
        path=self._sweep_return_path
        if self._operator_confirmed_sweep_return:
            contains_tcp=lambda _: True
        else:
            contains_tcp=self._tcp_inside_startup_envelope if path is None else path.contains_tcp
        fault=self._motion_boundary_fault(snapshot,workspace_contains=contains_tcp)
        if fault:
            raise BackendCommandError(f'arm_prepare_failed:{fault}')
        if motion_id is not None and snapshot.running_motion not in (None,motion_id):
            raise BackendCommandError('arm_prepare_failed:return_foreign_motion')
        if not self._joints_inside_limits(snapshot.target_q) or not contains_tcp(snapshot.target_tcp):
            raise BackendCommandError('arm_prepare_failed:return_target_outside_limits')
        if path is not None:
            self._check_bound_return_feedback(snapshot,path)

    def _before_snapshot_install(self,snapshot,read):
        if (snapshot.read_purpose=='state' and self._web_prepare_authorize is not None
                and self.sweep_prepare_entered and read.client is self._client
                and read.owner is self._snapshot_calls and read.generation==self._pump.generation
                and self._sweep_return_path is not None and self._sweep_return_page_fault is None):
            # Existing page reads can see an excursion between joint_move
            # samples. Let the owned preparation task handle the first fault.
            try:
                self._check_sweep_return_progress(snapshot,None)
            except BackendCommandError as error:
                self._sweep_return_page_fault=str(error)

    async def _call_joint_move(self,client,args,before_entry,require_current):
        if not self.sweep_prepare_enabled:
            return await super()._call_joint_move(client,args,before_entry,require_current)

        def mark_entered():
            require_current()
            before_entry()
            self.sweep_prepare_entered=True
            self._sweep_return_consumed=True
            if self._operator_confirmed_sweep_return:
                # Keep the return's stop window until the next motion epoch,
                # even if preparation authority is revoked while stopping.
                self._stop_verification_ns=OPERATOR_RETURN_STOP_VERIFICATION_NS

        def revoked():
            try:
                require_current()
            except RuntimeError:
                return True
            return False

        async def send():
            motion_id = await client.movej(*args,before_native_entry=mark_entered)
            if type(motion_id) is not int or not 0<motion_id<2**53:
                raise BackendCommandError('arm_prepare_failed:return_receipt_unknown')
            return motion_id

        try:
            result = await self._motion_calls.call('movej',send,.2,revoked=revoked,
                entered=lambda:self.sweep_prepare_entered)
            if self._operator_confirmed_sweep_return and getattr(self, 'ar60_enabled', False) is True:
                # The original input lease must still hold through receipt.
                require_current()
                self.sweep_return_acknowledged = True
            return result
        finally:
            if 'movej' in self._motion_calls.unknown_methods:
                self._latched_fault='stop_unverified'

    def require_sweep_ready_pose(self):
        self._web_authorize()
        self._web_fresh_feedback()
        snapshot=self._snapshot
        preflight=self._preflight_from_snapshot(snapshot)
        if not preflight.ready:
            raise BackendCommandError(f'arm_prepare_failed:{preflight.reason}')
        path=self._sweep_return_path
        if path is not None or self._sweep_prepare_from_current:
            anchor=self._bound_return_anchor
            if (anchor is None or not self._sweep_return_settled_feedback(snapshot)
                    or any(abs(q-a)>BOUND_READY_STABLE_DRIFT_RAD
                           for q,a in zip(snapshot.actual_q,anchor,strict=True))):
                raise BackendCommandError('arm_prepare_failed:bound_return_not_settled')
            if path is not None:
                self._check_bound_return_feedback(snapshot,path)
            else:
                self._check_sweep_return_geometry(snapshot,self._tcp_inside_startup_envelope)
            return
        if not self._sweep_joints_at_ready(snapshot):
            raise BackendCommandError('arm_prepare_failed:saved_ready_pose_mismatch')
        if not self._sweep_reports_rest(snapshot):
            raise BackendCommandError('arm_prepare_failed:reported_motion')

    def _sweep_joints_at_ready(self,snapshot):
        return all(abs(q-w)<=.001 for joints in (snapshot.actual_q,snapshot.target_q)
                   for q,w in zip(joints,self.settings.teleop_ready_q,strict=True))

    @staticmethod
    def _sweep_reports_rest(snapshot):
        return all(rate==0 for rates in (snapshot.actual_qd,snapshot.actual_qdd,
                   snapshot.target_qd,snapshot.target_qdd) for rate in rates)

    @staticmethod
    def _sweep_return_rates_at_rest(snapshot):
        return all(abs(v)<=BOUND_READY_REST_SPEED_RADPS
                   for rates in (snapshot.actual_qd,snapshot.target_qd) for v in rates)

    def _sweep_return_settled_feedback(self,snapshot):
        if snapshot.running_motion is not None or snapshot.motion_state not in (None,'FINISHED'):
            return False
        if self._sweep_return_path is None and not self._sweep_prepare_from_current:
            return self._sweep_joints_at_ready(snapshot) and self._sweep_reports_rest(snapshot)
        # The move owner separately checks FINISHED and actual endpoint error.
        # Acceleration spikes do not invalidate stationary joint positions.
        return ((self._operator_confirmed_sweep_return or all(
                    self._tcp_inside_startup_envelope(pose) for pose in (snapshot.actual_tcp,snapshot.target_tcp)))
                and all(abs(q-w)<=BOUND_READY_ACTUAL_TOLERANCE_RAD
                        for q,w in zip(snapshot.actual_q,self.settings.teleop_ready_q,strict=True))
                and all(abs(q-w)<=.001 for q,w in zip(snapshot.target_q,self.settings.teleop_ready_q,strict=True))
                and self._sweep_return_rates_at_rest(snapshot))

    def _state_message_from_snapshot(self,snapshot):
        state=super()._state_message_from_snapshot(snapshot)
        preflight=self._preflight_from_snapshot(snapshot)
        # Display evidence only: this does not set _preflight_ready or grant
        # entry authority, and it uses the exact sample behind this message.
        return state.model_copy(update=dict(preflight_ready=preflight.ready,preflight_reason=preflight.reason,
            **({'robot_sample_mono_ns':snapshot.captured_ns} if self.position_real_continuous_sweep else {})))

    def _hold_page_reads(self):
        return self._observer_window.begin()

    def _release_page_reads(self,lease):
        self._observer_window.finish(lease)

    def _publish_sweep_display(self,binding,snapshot):
        self._sweep_display=None if snapshot is None else (binding,self._pump.generation,snapshot)

    def _sweep_owns_feedback(self):
        return self.position_real_continuous_sweep and (self.position_busy or self._observer_window.active)

    def _snapshot_installs_motion_feedback(self,read_purpose):
        # Even a fallback page read may not displace a control worker's sample.
        return read_purpose!='state' or not self._sweep_owns_feedback()

    def _faulted_write_display(self):
        unknown = self._motion_calls.unknown_methods
        if self._snapshot is None or not self._latched_fault:
            return None
        claw_fault = self.position_real_grasp_controls and unknown=={'set_claw'}
        sweep_fault = (self.position_real_continuous_sweep and self._latched_fault=='stop_unverified'
                       and unknown=={'towardj'})
        if claw_fault or sweep_fault:
            # The page cannot resolve an unknown write by polling. Display
            # the fault on the last sample; the owned stop still reads live.
            return self._state_message_from_snapshot(self._snapshot)
        return None

    async def get_state_for_stop_completion(self):
        display=self._faulted_write_display()
        if display is not None:return display
        snapshot=await self._finish_page_read(self._read_snapshot(read_purpose='stop_completion'))
        return self._state_message_from_snapshot(snapshot)

    async def get_state(self):
        if not self.position_real_continuous_sweep:
            return await super().get_state()
        display=self._faulted_write_display()
        if display is not None:return display
        if self._sweep_display is not None:
            binding,generation,snapshot=self._sweep_display
            # During a sweep, the control worker already owns feedback polling.
            # Reuse its sample for presentation up to the existing progress
            # read bound, keeping the original sample timestamp.
            display_age_limit = (self._snapshot_read_timeout_ns('position_progress')
                if self._sweep_owns_feedback() else INPUT_NS)
            if (binding is self.position_binding and binding.connection is self._client
                    and generation==self._pump.generation and not self._disconnecting
                    and not self.position_aborted and not self._latched_fault and not self._pump.fault
                    and not self._snapshot_calls.unknown_methods and not self._motion_calls.unknown_methods
                    and not self._stop_lock.locked() and 0<=self._clock()-snapshot.captured_ns<display_age_limit):
                return self._state_message_from_snapshot(snapshot)
        return await self._finish_page_read(super().get_state())

    @staticmethod
    async def _finish_page_read(read):
        # Closing the page does not cancel an owned SDK observation or extend
        # its deadline. Join it before propagating cancellation to the sender.
        task=asyncio.create_task(read)
        try:
            return await asyncio.shield(task)
        except asyncio.CancelledError:
            while not task.done():
                try:
                    await asyncio.wait({task})
                except asyncio.CancelledError:
                    continue
            if not task.cancelled():
                task.exception()
            raise

    async def _read_retained_task_state(self,client,motion_id,latencies,deadline_ns,read_purpose):
        if not self.position_real_continuous_sweep:
            return await super()._read_retained_task_state(client,motion_id,latencies,deadline_ns,read_purpose)

        owner=self._snapshot_calls
        key=(client,owner,self._pump.generation,motion_id)
        if (read_purpose in ('state','position_progress') and key==self._sweep_finished_task
                and client is self._client and not owner.closed and not owner.unknown_methods
                and not self._latched_fault and not self._motion_calls.unknown_methods):
            # The terminal task result is reusable. All robot state, positions,
            # rates and running task IDs are still independently observed.
            return 'FINISHED'
        state=await super()._read_retained_task_state(client,motion_id,latencies,deadline_ns,read_purpose)
        if (client is self._client and owner is self._snapshot_calls and not owner.closed
                and not owner.unknown_methods and self._pump.generation==key[2]
                and isinstance(state,str) and state.strip().upper()=='FINISHED'):
            self._sweep_finished_task=key
        else:
            self._sweep_finished_task=None
        return state

    async def _read_snapshot_input_fields(self,client,latencies,deadline_ns,**kwargs):
        if kwargs['read_purpose']=='stop_verification':
            return await super()._read_snapshot_input_fields(client,latencies,deadline_ns,**kwargs)
        owner=self._snapshot_calls;generation=self._pump.generation
        def check():
            if (client is not self._client or owner is not self._snapshot_calls or owner.closed
                    or owner.unknown_methods
                    or (kwargs['read_purpose']!='state' and generation!=self._pump.generation)):
                raise BackendCommandError('position_snapshot_binding_changed')
        async def connected():
            check()
            value=await self._timed('is_connected',client.is_connected,latencies,deadline_ns=deadline_ns)
            check()
            if not value:raise BackendCommandError('robot_disconnected')
        check()
        # These are read-only requests on an already-created client. One shared
        # original deadline; no additional query, retry or timestamp renewal.
        tasks=(asyncio.create_task(connected(),name='finite-snapshot-connected'),
            asyncio.create_task(self._read_snapshot_fields(client,latencies,deadline_ns,**kwargs),
                name='finite-snapshot-fields'))
        self._finite_snapshot_wrappers.update(tasks)
        def completed(done):
            self._finite_snapshot_wrappers.discard(done)
            if not done.cancelled():done.exception()
        for task in tasks:task.add_done_callback(completed)
        try:
            await asyncio.wait(tasks,return_when=asyncio.FIRST_EXCEPTION)
            for task in tasks:
                if task.done() and (task.cancelled() or task.exception() is not None):task.result()
            check()
            return tasks[1].result()
        except BaseException:
            for task in tasks:
                if not task.done() and not task.cancelling():task.cancel()
            raise

    async def _read_snapshot_fields(self,client,latencies,deadline_ns,**kwargs):
        if kwargs['read_purpose']=='stop_verification' and not self.position_real_continuous_sweep:
            return await super()._read_snapshot_fields(client,latencies,deadline_ns,**kwargs)
        # Stop still checks connectivity first and reads the retained task
        # independently. The six fields use the same deadline as before.
        fields=await self._web_parallel_snapshot_fields(client,latencies,deadline_ns,**kwargs)
        if (kwargs['read_purpose'] in ('state','stop_completion')
                and getattr(self,'_sweep_page_excursion_m',None) is not None):
            from app.control.real_arm_sweep import tcp_box_excursion_m
            from app.robots.lebai_codec import pose_from_lebai
            # Still under the SDK lock. An invalid pose must not permit rearm.
            try:
                point=pose_from_lebai(fields['values'][2]['actual_tcp_pose']).p
                excursion=tcp_box_excursion_m(point,self.settings.startup_tcp_min_m,self.settings.startup_tcp_max_m)
            except (KeyError,TypeError,ValueError,BackendCommandError):
                self._sweep_page_excursion_m=math.inf
                raise
            self._sweep_page_excursion_m=max(self._sweep_page_excursion_m,excursion)
        return fields

    async def _web_parallel_snapshot_fields(self,client,latencies,deadline_ns,*,check_motion_generation=True,**kwargs):
        owner=self._snapshot_calls;generation=self._pump.generation
        def check():
            if (client is not self._client or owner is not self._snapshot_calls or owner.closed
                    or owner.unknown_methods
                    or (check_motion_generation and kwargs['read_purpose']!='state' and generation!=self._pump.generation)):
                raise BackendCommandError('position_snapshot_binding_changed')
        from app.commissioning.finite_diagnostic import FiniteWindowDiagnosticAdapter
        return await FiniteWindowDiagnosticAdapter._parallel_snapshot_fields(self,client,latencies,
            deadline_ns,check=check,include_raw_kinematics=kwargs['include_raw_kinematics'],
            time_kinematics=kwargs['read_purpose']=='position_progress')

    async def disconnect(self):
        for task in tuple(self._finite_snapshot_wrappers):
            if not task.done():task.cancel()
        return await super().disconnect()

    async def home(self,*args,**kwargs):raise BackendCommandError('position_web_home_disabled')
    async def submit_tcp(self,*args,**kwargs):raise BackendCommandError('position_web_stream_disabled')
    async def command_tcp(self,*args,**kwargs):raise BackendCommandError('position_web_stream_disabled')
    async def submit_catch_up(self,*args,**kwargs):raise BackendCommandError('position_web_stream_disabled')
