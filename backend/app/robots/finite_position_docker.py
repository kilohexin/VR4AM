"""Official Docker adapter; it cannot select a non-loopback native endpoint."""
import asyncio
import time
import math
from pathlib import Path
from app.robots.finite_position_web import RealFinitePositionAdapter
from app.robots.lebai_sdk_bridge import connect_docker_simulator_client
from app.commissioning.finite_position_site import MdhPositionModel


class DockerFinitePositionAdapter(RealFinitePositionAdapter):
    _stop_blocking_motion_methods=RealFinitePositionAdapter._stop_blocking_motion_methods | {'movel','towardj'}
    _immediate_stop_latch_methods=RealFinitePositionAdapter._immediate_stop_latch_methods | {'movel','towardj'}
    position_policy='finite_position_docker'
    _position_joint_speed_cap=.6
    _position_rate_epsilon=1e-9  # Simulator differentiation can return 0.2000000000035 for 0.2.
    position_step_m=.008
    position_angle_step_rad=math.radians(1.5)
    position_rotation_range_rad=math.radians(90.)
    position_spin_enabled=True
    position_continuous_gestures=True
    _position_estimated_duration_s=4.8  # 5-s coarse arrival window less 200-ms margin
    gripper_provider='local_virtual'
    _stop_rpc_timeout_s=1.
    _stop_verification_ns=2_000_000_000
    _stop_cleanup_grace_s=3.5
    position_offline_prepare_scheduler=True
    position_idle_input_guard=True

    def __init__(self,settings,*,client_factory=None,docker_test_container=None,**kwargs):
        if docker_test_container is not None and (type(docker_test_container) is not str or not docker_test_container):
            raise ValueError('invalid_docker_test_selection')
        self._docker_test_container=docker_test_container
        if (settings.ip!='127.0.0.1' or settings.mode!='control'
                or not 0<settings.control.max_joint_speed_radps<=.6
                or not 0<settings.control.max_joint_acceleration_radps2<=.2):
            raise ValueError('docker_simulator_profile_required')
        self.position_vr_enabled=True;self.position_pitch_enabled=True
        kwargs.setdefault('clock',time.perf_counter_ns)
        self._docker_native=client_factory is None;self._docker_admission=None;self._docker_ready_client=None
        from app.robots.lebai_motion_calls import OwnedMotionCalls
        self._docker_bootstrap_calls=OwnedMotionCalls(verify_completion_authority=True)
        self._docker_bootstrap_closed=False
        self._docker_connecting=False
        self._docker_finished_task=None
        self._docker_display_sample=None
        self._docker_entry_owner=None
        self._docker_page_reads=asyncio.Event();self._docker_page_reads.set()
        async def factory(ip):
            if ip!='127.0.0.1':raise ValueError('docker_simulator_loopback_required')
            if self._docker_ready_client is None:raise ValueError('docker_simulator_not_initialized')
            return self._docker_ready_client
        self._initialize_web_core(settings,client_factory=client_factory or factory,
            position_model=MdhPositionModel.from_settings(settings),authorize=lambda:None,
            backend_label='LEBAI_DOCKER',**kwargs)
        self._position_sources.add(Path(__file__))
        self._position_sources.update((Path(__file__).with_name('lebai_sdk_bridge.py'),
            Path(__file__).parents[1]/'digital_twin/docker_runtime.py'))
        self._position_sources.update((Path(__file__).with_name('blended_position_docker.py'),
            Path(__file__).with_name('blended_position_path.py'),
            Path(__file__).with_name('blended_pose_docker.py'),
            Path(__file__).with_name('blended_rotation_docker.py'),Path(__file__).with_name('blended_rotation_path.py')))
        self._position_sources.update((Path(__file__).parents[1]/'digital_twin/docker_kinematics.py',
            Path(__file__).parents[1]/'commissioning/native_jog_mdh.py',
            Path(__file__).parents[1]/'commissioning/finite_position_site.py'))
        self._position_sources.update((Path(__file__).parents[1]/'control/docker_pvat_input.py',
            Path(__file__).parents[1]/'control/docker_pvat_session.py',
            Path(__file__).parents[3]/'scripts/docker_pvat_live.lua'))
        self._position_sources.update(Path(__file__).parents[1]/'control'/name for name in (
            'docker_pose_session.py','docker_pose_profile.py','vr_pose_reference.py','vr_pose_input.py','vr_pose_mailbox.py'))
        self._position_sources.update(Path(__file__).parents[3]/'scripts'/name for name in (
            'docker_pose_live.lua','vr_pose_mailbox.lua','vr_pose_tracker.lua','vr_pose_path.lua'))
        self._position_sources.update(Path(__file__).parents[1]/'control'/name
            for name in ('docker_grasp_session.py','endpoint_follow.py','cartesian_pvat_reference.py'))
        self._position_identity=self._source_identity();self._position_metadata=self._source_metadata()

    async def connect(self):
        if self._docker_connecting:raise ValueError('docker_bootstrap_pending')
        self._docker_connecting=True
        try:return await self._connect_once()
        finally:self._docker_connecting=False

    def verify_docker_target(self):
        from app.digital_twin.docker_runtime import verify_local_docker
        container=getattr(self,'_docker_test_container',None)
        if container is None:return verify_local_docker()
        admitted=self._docker_admission
        return verify_local_docker(admitted['container_id'] if admitted else container,isolated_test=True)

    async def _connect_once(self):
        if self._docker_native:
            if self._docker_bootstrap_calls.unknown_methods:
                raise ValueError('docker_bootstrap_result_unknown')
            if self._docker_bootstrap_closed:
                raise ValueError('docker_bootstrap_closed')
            if self._docker_bootstrap_calls.tasks:
                raise ValueError('docker_bootstrap_pending')
            if self._docker_ready_client is not None:
                return await super().connect()
            from app.digital_twin.docker_runtime import verify_local_docker,ensure_docker_idle,ensure_docker_speed
            self._docker_admission=await asyncio.to_thread(self.verify_docker_target)
            owner=self._docker_bootstrap_calls
            def check():
                if (self._docker_bootstrap_closed or owner is not self._docker_bootstrap_calls
                        or owner.unknown_methods):raise ValueError('docker_bootstrap_revoked')
            async def initialize():
                check()
                client=await connect_docker_simulator_client(**({'isolated_test':True} if self._docker_test_container is not None else {}))
                check()
                await ensure_docker_idle(client,check=check)
                self._docker_velocity_factor=await ensure_docker_speed(client,check=check)
                from app.digital_twin.docker_kinematics import admit_local_fk
                client=await admit_local_fk(client,self.position_model,check=check)
                check()
                from app.digital_twin.virtual_claw import DockerArmWithVirtualClaw
                return DockerArmWithVirtualClaw(client,clock=self._clock)
            self._docker_ready_client=await self._docker_bootstrap_calls.call(
                'initialize_simulator',initialize,15,revoked=lambda:self._docker_bootstrap_closed)
        return await super().connect()

    async def disconnect(self):
        self._docker_entry_owner=None;self._docker_page_reads.set()
        self._docker_bootstrap_closed=True
        self._docker_bootstrap_calls.close()
        return await super().disconnect()

    def _ensure_stop_transaction(self):
        # L Master can move the virtual controller between project sessions.
        # A completed stop's anchor/deadline must not describe that new task.
        # Never replace a pending/failed stop or an owned actuator obligation.
        import math
        from app.robots.lebai_adapter import _STOP_JOINT_DRIFT_RAD,_STOP_TCP_DRIFT_M
        old=self._stop_transaction;s=self._snapshot
        anchor=old.stable_anchor if old is not None else None
        if (old is not None and old.confirmed and not old.unresolved and anchor is not None
                and s is not None and 0<=self._clock()-s.captured_ns<100_000_000
                and not self._latched_fault and not self._motion_calls.unknown_methods
                and not self._snapshot_calls.unknown_methods and not self._motion_calls.tasks
                and not self.position_busy and not self._motion_accepted
                and not self._motion_write_stop_required and not self._gripper_active
                and (s.raw_running_motion!=anchor.raw_running_motion
                    or max(abs(a-b) for a,b in zip(s.actual_q,anchor.actual_q))>_STOP_JOINT_DRIFT_RAD
                    or math.dist(s.actual_tcp.p,anchor.actual_tcp.p)>_STOP_TCP_DRIFT_M)):
            self._stop_transaction=None
            self._schedule_sdk_diagnostic(dict(kind='docker_external_motion_epoch',
                previous_stop_episode=old.episode_id,reason='observed_after_confirmed_stop'))
        super()._ensure_stop_transaction()

    def docker_idle_input_safe(self):
        """No owned actuator operation exists; this is not a stopping result."""
        if self.position_idle_input_guard is not True or not self.web_idle_close_safe():return False
        try:self._check_known_snapshot_fault(self._client,self._pump.generation)
        except Exception:return False
        # This only proves this connection never acquired actuator obligations.
        # An old display sample does not create an obligation to issue stop.
        # It grants no readiness: unlock/prepare keep their fresh preflight.
        return True

    def docker_quiet_close_safe(self):
        """Completed owned actions permit draining a read, never skipping stop."""
        s=self._snapshot
        return bool(self._client is not None and s is not None and s.robot_state.value=='IDLE'
            and s.running_motion is None and not self.position_busy and not self._stop_lock.locked()
            and not self._gripper_active and not self._motion_accepted
            and not self._motion_write_stop_required and not self._latched_fault
            and self._web_prepare_authorize is None and self._web_entry_plan is None
            and not self._motion_calls.tasks and not self._motion_calls.unknown_methods
            and not self._snapshot_calls.unknown_methods
            and not self._snapshot_calls.closed and not self._pump.has_pending
            and all(x==0 for v in (s.actual_qd,s.target_qd,s.actual_qdd,s.target_qdd) for x in v))

    def _snapshot_read_timeout_ns(self,read_purpose):
        # Presentation has its own read budget. Captured time is unchanged and
        # pose admission/native feedback retain their independent freshness.
        # A delayed simulator grasp observation may return without granting a
        # write lease. Preflight and stop keep their stricter, separate deadlines.
        native=type(self) is DockerFinitePositionAdapter and self._docker_native
        fixed_grasp=native and getattr(self,'position_fixed_grasp_vr',False) is True
        pose_display=fixed_grasp or (native and getattr(self,'position_pose_follow_vr',False) is True)
        if read_purpose=='state' and (pose_display or self.docker_idle_input_safe()):return 1_000_000_000
        if read_purpose=='position_progress' and fixed_grasp:return 500_000_000
        return super()._snapshot_read_timeout_ns(read_purpose)

    async def _read_snapshot_fields(self,client,latencies,deadline_ns,**kwargs):
        # Connection overlaps normal reads; stop verification still checks it first.
        # Retained task state remains after this group.
        # Keep all fields and original stop predicates; only scheduling differs.
        # Stop observations remain owned by the connection/read owner, even if
        # a concurrent preparation failure revokes motion permission again.
        # They confer no permission to send motion. All fields/deadlines and
        # unknown-result checks remain mandatory, as in the serial stop reader.
        return await self._web_parallel_snapshot_fields(client,latencies,deadline_ns,
            check_motion_generation=kwargs['read_purpose']!='stop_verification',**kwargs)

    async def _position_progress(self,motion_id,authorize):
        # Task IDs refer to one immutable owned target. Read its state first,
        # then new kinematics so waiting for the status cannot age that sample.
        # Arrival still requires FINISHED, IDLE, matching task and stable feedback.
        key=self._docker_task_key(motion_id)
        if self._docker_finished_task==key:
            state='FINISHED'
        else:
            state=await self._position_math('get_motion_state',lambda:self._client.get_motion_state(motion_id),authorize)
            if str(state).upper()=='FINISHED':self._docker_finished_task=key
        authorize();self._position_health(self.position_binding)
        sample=await self._read_snapshot(read_purpose='position_progress')
        # Presentation may reuse this owned observation, never renew its timestamp.
        self._docker_display_sample=(self._client,self.position_binding,self._pump.generation,sample)
        return sample,state

    async def _position_math(self,name,operation,authorize):
        from app.digital_twin.virtual_claw import DockerArmWithVirtualClaw
        from app.digital_twin.docker_kinematics import _VerifiedLocalFK
        ready=self._docker_ready_client
        if (name=='kinematics_forward' and type(ready) is DockerArmWithVirtualClaw
                and type(ready.native) is _VerifiedLocalFK and self._client is not None
                and self._client.native is ready):
            # Local FK has no native wait: yield between sampled points so
            # current input/revocation callbacks are not starved by the audit.
            # No feedback/input timestamp is renewed here. Recheck afterwards.
            client,binding=self._client,self.position_binding
            await asyncio.sleep(0)
            authorize();self._position_health(binding)
            if (client is not self._client or ready is not self._docker_ready_client
                    or client.native is not ready):raise ValueError('position_binding_unavailable')
            result=await operation()
            authorize();self._position_health(binding)
            if client is not self._client:raise ValueError('position_binding_unavailable')
            return result
        return await super()._position_math(name,operation,authorize)

    def _docker_task_key(self,motion_id):
        return (self._client,self._snapshot_calls,self._pump.generation,self.position_binding,motion_id)

    @staticmethod
    def _docker_same_task(left,right):
        return bool(left is not None and all(left[i] is right[i] for i in (0,1,3))
            and left[2]==right[2] and left[4]==right[4])

    async def _read_retained_task_state(self,client,motion_id,latencies,deadline_ns,read_purpose):
        # A FINISHED task is terminal, not evidence of physical settling. Only
        # reuse its identity for display or the same finite step. A stopped
        # display does not need to poll an immutable FINISHED task every frame.
        # All pose/rate/fault samples remain newly read with original timestamps.
        key=self._docker_task_key(motion_id)
        pose_display=(type(self) is DockerFinitePositionAdapter and self._docker_native
            and getattr(self,'position_pose_follow_vr',False) is True)
        if (client is self._client and (read_purpose=='state' and pose_display or self.position_busy) and not self.position_aborted
                and not self._snapshot_calls.closed
                and self._docker_same_task(self._docker_finished_task,key)
                and not self._snapshot_calls.unknown_methods):
            return 'FINISHED'
        state=await super()._read_retained_task_state(client,motion_id,latencies,deadline_ns,read_purpose)
        if (client is self._client and not self.position_aborted and not self._snapshot_calls.closed
                and not self._snapshot_calls.unknown_methods and str(state).upper()=='FINISHED'
                and self._docker_same_task(key,self._docker_task_key(motion_id))):
            self._docker_finished_task=key
        return state

    def _release_page_reads(self,owner):
        if owner is self._docker_entry_owner:
            self._docker_entry_owner=None;self._docker_page_reads.set()

    def _hold_page_reads(self):
        if self._docker_entry_owner is not None:raise ValueError('position_busy')
        owner=object();self._docker_entry_owner=owner;self._docker_page_reads.clear()
        return owner

    async def plan_step(self,*args,**kwargs):
        owner=self._hold_page_reads()
        try:return await super().plan_step(*args,**kwargs)
        except BaseException:
            self._release_page_reads(owner)
            raise

    async def get_state(self):
        if self._docker_native:
            # Socket task cancellation must not abandon snapshot RPC ownership
            # during motion OR after it drains. Closing an idle page can still
            # overlap a native presentation read; join it before disconnecting.
            task=asyncio.create_task(self._get_docker_state())
            try:return await asyncio.shield(task)
            except asyncio.CancelledError:
                while not task.done():
                    try:await asyncio.shield(task)
                    except asyncio.CancelledError:continue
                # Retrieve any exception; its native ownership remains recorded.
                try:task.result()
                except Exception:pass
                raise
        return await self._get_docker_state()

    def _state_message_from_snapshot(self, snapshot):
        state = super()._state_message_from_snapshot(snapshot)
        if self._docker_native and getattr(self, 'position_fixed_grasp_vr', False) is True:
            return state.model_copy(update={'robot_sample_mono_ns': snapshot.captured_ns})
        return state

    def _cached_docker_state(self):
        cached=self._docker_display_sample
        fixed_grasp_progress=(cached is not None and self._docker_native
            and getattr(self,'position_fixed_grasp_vr',False) is True
            and cached[3].read_purpose=='position_progress')
        # The grasp worker already reads progress at rest and between targets.
        # Reuse it for display during that window without changing write ages.
        display_age_ns=160_000_000 if fixed_grasp_progress else 100_000_000
        if fixed_grasp_progress and self.position_busy and getattr(self,'position_arm_sweep_vr',False) is True:
            # A brief slow progress read should not queue a second native
            # display read. Preserve capture time and the separate write lease.
            display_age_ns=self._snapshot_read_timeout_ns('position_progress')
        if (cached is not None and (self.position_busy or fixed_grasp_progress) and not self.position_aborted
                and not self._disconnecting and not self._latched_fault and not self._pump.fault
                and not self._snapshot_calls.unknown_methods and not self._motion_calls.unknown_methods
                and cached[0] is self._client and cached[1] is self.position_binding
                and cached[2]==self._pump.generation
                and 0<=self._clock()-cached[3].captured_ns<display_age_ns):
            return self._state_message_from_snapshot(cached[3])

    async def _get_docker_state(self):
        cached=self._cached_docker_state()
        if cached is not None:return cached
        # Only UI polling yields. Planning/revalidation/progress/stop reads keep
        # their own native ownership and deadlines. Do not substitute a cache.
        if self._docker_entry_owner is not None:
            try:await asyncio.wait_for(self._docker_page_reads.wait(),timeout=1.)
            except TimeoutError:pass
            cached=self._cached_docker_state()
            if cached is not None:return cached
        state=await super().get_state()
        if (getattr(self,'position_pose_follow_vr',False) is True and self.position_busy
                and self._snapshot is not None):
            # Presentation can reuse this just-completed owned read, with its
            # ORIGINAL capture time. Controller feedback/freshness are separate.
            self._docker_display_sample=(self._client,self.position_binding,self._pump.generation,self._snapshot)
        return state

    async def execute_step(self,*args,**kwargs):
        self._docker_finished_task=None
        self._docker_display_sample=None
        owner=self._docker_entry_owner;entered=kwargs['on_entered']
        def native_entered():
            entered();self._release_page_reads(owner)
        kwargs['on_entered']=native_entered
        try:return await super().execute_step(*args,**kwargs)
        finally:
            self._docker_finished_task=None;self._docker_display_sample=None;self._release_page_reads(owner)

    async def _position_progress_pause(self,started_ns):
        # Reads already consume the sample period. Do not add 20 ms on top.
        await self._sleep(max(0,20_000_000-(self._clock()-started_ns))/1_000_000_000)

    async def _wait_for_next_stop_sample(self,read_started_ns):
        await self._position_progress_pause(read_started_ns)

    def fixed_grasp_stop_confirmed(self):
        stop = self._stop_transaction
        return (
            self._docker_native and getattr(self, "position_fixed_grasp_vr", False) is True
            and self._docker_admission is not None and stop is not None and stop.confirmed
            and not stop.unresolved and not self._latched_fault
            and not self._motion_calls.unknown_methods and not self._snapshot_calls.unknown_methods
            and not self._motion_calls.tasks and not self._motion_accepted
            and not self._motion_write_stop_required
        )

    def parallel_virtual_claw_available(self):
        from app.digital_twin.virtual_claw import DockerArmWithVirtualClaw
        return (type(self) is DockerFinitePositionAdapter and self._docker_native
            and (getattr(self,'position_pvat_vr',False) or getattr(self,'position_fixed_grasp_vr',False))
            and type(self._docker_ready_client) is DockerArmWithVirtualClaw)

    async def command_parallel_virtual_claw(self,value,*,authorize):
        if not self.parallel_virtual_claw_available():raise ValueError('virtual_parallel_claw_unavailable')
        if type(value) not in (int,float) or not math.isfinite(value) or not 0<=value<=1:
            raise ValueError('virtual_claw_invalid_target')
        authorize();self._position_health(self.position_binding)
        # This exact local model does not yield or call the physical SDK.
        await self._docker_ready_client.set_claw(30.,(1-value)*100)
        authorize()
