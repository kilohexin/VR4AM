"""Preview by default. Explicit, bounded real webpage; never run on import."""
import argparse
import asyncio
from collections import Counter
from dataclasses import asdict
from datetime import UTC,datetime,timedelta
import hashlib
import json
import math
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
COMMON_CONFIG=ROOT/'config/default.yaml'
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'backend'))
from scripts import real_robot_finite_position as single
from app.control.ar60_smooth import PROFILE
from app.control.robot_control import AR60_RETURN_MONITOR_NS
from app.control.docker_grasp_session import SWEEP_FINE_TARGET_DELTA_M, SWEEP_MAX_FEEDBACK_LEAD_NS, SWEEP_TARGET_DELTA_M
from app.control.finite_position_types import REAL_SWEEP_ESTIMATED_DURATION_S, REAL_SWEEP_MAX_STEPS
from app.control.real_arm_sweep import (REAL_SWEEP_TOWARDJ_REPLY_TIMEOUT_S, READY_RETURN_PATH_JOINT_TOLERANCE_RAD, READY_RETURN_PATH_SAMPLES,
    READY_RETURN_PATH_TCP_PADDING_M, SWEEP_EDGE_RESERVE_M, SWEEP_FEEDBACK_LEAD_NS, SWEEP_SETTLED_JOINT_RAD,
    SWEEP_SETTLED_OFFSET_M)
from app.robots.finite_position_web import (BOUND_READY_ACTUAL_TOLERANCE_RAD, BOUND_READY_REST_SPEED_RADPS,
    BOUND_READY_STABLE_DRIFT_RAD, CONTINUOUS_SWEEP_STOP_CLEANUP_GRACE_S, CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S,
    OPERATOR_RETURN_STOP_VERIFICATION_NS)

CONFIRM='I_APPROVE_ONE_BOUNDED_WEB_FINITE_POSITION_AND_PROGRESSIVE_GRIPPER_SESSION'
CONFIRM_CONTINUOUS='I_APPROVE_ONE_REAL_TOWARDJ_GRIP_SESSION'
CONFIRM_CONTINUOUS_RETURN='I_APPROVE_ONE_READY_MOVEJ_AND_REAL_TOWARDJ_GRIP_SESSION'
BOUND_RETURN_CONFIRM_SUFFIX='_WITH_BOUND_READY_RETURN_PATH'
OBSERVER_CONFIRM_SUFFIX='_WITH_READ_ONLY_KINEMATICS_OBSERVER'
GRASP_CONFIRM_SUFFIX='_WITH_CLAW_TOOL_SPIN_AND_GRASP_POSES'
DURATION_NS=300_000_000_000
CLEANUP_NS=5_000_000_000
MOVE_LIMIT=21  # one preparation and at most twenty finite Cartesian steps
CLAW_LIMIT=100
GRASP_POSE_LIMIT=12
GRASP_CLAW_FORCE_LIMIT=30
STOP_LIMIT=4
OPERATOR_RETURN_CONFIRM='I_APPROVE_REAL_TOWARDJ_GRIP_SESSION_ONE_READY_MOVEJ_PER_OPERATOR_CONFIRMED_PREPARE'
READ_LIMIT=100000


class WebWindow:
    """One connection and a profile-specific session policy."""
    READS=frozenset({'is_connected','get_robot_state','get_estop_reason','get_kin_data',
        'get_tcp','get_claw','get_running_motion','get_motion_state','get_velocity_factor',
        'kinematics_inverse','kinematics_forward'})

    def __init__(self,identity_check,*,clock=time.perf_counter_ns,arm_sweep=False,continuous_sweep=False,
                 prepare_return=None,prepare_return_path=None,prepare_current_target=None,grasp_controls=False,
                 operator_confirmed_return=False):
        if continuous_sweep and not arm_sweep:raise ValueError('position_continuous_scope_requires_sweep')
        if prepare_return is not None and not continuous_sweep:
            raise ValueError('ready_return_requires_continuous_sweep')
        if prepare_current_target is not None and (not continuous_sweep or prepare_return is not None):
            raise ValueError('ready_return_current_requires_separate_continuous_scope')
        if operator_confirmed_return and prepare_current_target is None:
            raise ValueError('operator_confirmed_return_requires_saved_target')
        if prepare_return_path is not None and prepare_return != (prepare_return_path.start,prepare_return_path.target):
            raise ValueError('ready_return_path_endpoint_mismatch')
        if type(grasp_controls) is not bool or (grasp_controls and not continuous_sweep):
            raise ValueError('grasp_controls_require_continuous_sweep')
        self.identity_check=identity_check;self.clock=clock;self.started=clock()
        self.continuous_sweep=continuous_sweep
        self.duration_ns=None if continuous_sweep else DURATION_NS
        self.entries=Counter();self.native_entries=Counter();self.write_failed=False
        self.grasp_controls=grasp_controls
        self.claw_limit=CLAW_LIMIT if grasp_controls or not arm_sweep else 0
        self.prepare_return=prepare_return
        self.prepare_return_path=prepare_return_path
        self.prepare_current_target=prepare_current_target
        self.operator_confirmed_return=operator_confirmed_return
        if continuous_sweep:
            self.move_limit=None if operator_confirmed_return else int(
                prepare_return is not None or prepare_current_target is not None)
        else:
            self.move_limit=REAL_SWEEP_MAX_STEPS if arm_sweep else MOVE_LIMIT

    def check_scope(self):
        if self.write_failed:raise ValueError('position_web_write_unknown')
        elapsed=self.clock()-self.started
        if elapsed<0 or (self.duration_ns is not None and elapsed>=self.duration_ns):
            raise ValueError('position_web_scope_expired')

    def check(self):
        self.check_scope()
        self.identity_check()
        self.check_scope()

    def entry(self,name):
        if name in self.READS:
            elapsed=self.clock()-self.started
            if elapsed<0 or (self.duration_ns is not None
                    and (elapsed>=self.duration_ns+CLEANUP_NS or self.entries['reads']>=READ_LIMIT)):
                raise ValueError('position_web_read_budget')
            self.entries['reads']+=1
        elif name=='stop_move':
            # A late/unknown stop remains failed. This budget never retries it.
            # Explicitly re-preparable sessions retain a stop for every new
            # motion epoch. StopTransaction still makes each stop single-entry.
            if not self.operator_confirmed_return and self.entries[name]>=STOP_LIMIT:
                raise ValueError('position_web_stop_budget')
        elif name in ('connect','movej','set_claw','towardj','movel'):
            self.check()
            cap={'connect':1,'movej':self.move_limit,'set_claw':self.claw_limit,
                'towardj':None if self.continuous_sweep else 0,
                'movel':GRASP_POSE_LIMIT if self.grasp_controls else 0}[name]
            if cap is not None and self.entries[name]>=cap:raise ValueError('position_web_action_budget')
        else:raise ValueError('position_web_method_disabled')
        self.entries[name]+=1


class WindowClient:
    """Narrow native surface; no discover/start/reset/Home/resume/PVAT."""
    def __init__(self,native,window):self.native=native;self.window=window

    @property
    def _position_prepare_start_q(self):
        return self.window.prepare_return[0] if self.window.prepare_return is not None else None

    @property
    def _position_prepare_return_path(self):
        return self.window.prepare_return_path

    @property
    def _position_prepare_current_target(self):
        return self.window.prepare_current_target

    @property
    def _position_operator_confirmed_return(self):
        return self.window.operator_confirmed_return

    def _position_check_read_scope(self):
        self.window.check_scope()

    async def _position_guarded_movej(self,args,check):
        target=self.window.prepare_current_target
        if self.window.prepare_return is not None:
            target=self.window.prepare_return[1]
        if target is not None:
            if (tuple(args[0]),*args[1:])!=(target,.2,.05,0.,0.):
                raise ValueError('ready_return_fixed_movej_required')
        self.window.entry('movej')
        check()  # after identity/budget work, immediately before native SDK
        self.window.native_entries['movej']+=1
        try:
            result=await self.native.movej(*args)
            if target is not None and (type(result) is not int or not 0<result<2**53):
                raise ValueError('ready_return_invalid_motion_id')
            return result
        except BaseException:self.window.write_failed=True;raise

    async def _position_guarded_claw(self,args,check):
        if self.window.grasp_controls and not (
            len(args)==2 and type(args[0]) is int and 0<args[0]<=GRASP_CLAW_FORCE_LIMIT
            and type(args[1]) is int and 0<=args[1]<=100
        ):
            raise ValueError('position_grasp_claw_outside_scope')
        self.window.entry('set_claw');check()
        self.window.native_entries['set_claw']+=1
        try:return await self.native.set_claw(*args)
        except BaseException:self.window.write_failed=True;raise

    async def _position_guarded_towardj(self,args,enter):
        self.window.entry('towardj')
        if not enter():return None
        self.window.native_entries['towardj']+=1
        try:return await self.native.towardj(*args)
        except BaseException:self.window.write_failed=True;raise

    def _position_towardj_available(self):
        return self.window.continuous_sweep and callable(getattr(self.native,'towardj',None))

    def _position_grasp_available(self):
        return self.window.grasp_controls and all(callable(getattr(self.native,name,None))
                                                   for name in ('set_claw','movel'))

    async def _position_guarded_movel(self,args,enter):
        if (len(args)!=5 or args[1:]!=(.10,.15,0.,0.) or not isinstance(args[0],dict)
                or set(args[0])!={'x','y','z','rx','ry','rz'}
                or not all(type(x) in (int,float) and math.isfinite(x) for x in args[0].values())):
            raise ValueError('position_grasp_switch_outside_scope')
        self.window.entry('movel')
        if not enter():return None
        self.window.native_entries['movel']+=1
        try:return await self.native.movel(*args)
        except BaseException:self.window.write_failed=True;raise

    def __getattr__(self,name):
        if name not in WebWindow.READS|{'movej','set_claw','stop_move'}:raise AttributeError(name)
        if self.window.continuous_sweep and name in ('movej','set_claw'):raise AttributeError(name)
        method=getattr(self.native,name)
        async def call(*args,**kwargs):
            self.window.entry(name)
            self.window.native_entries[name]+=1
            try:return await method(*args,**kwargs)
            except BaseException:
                if name in ('movej','set_claw','stop_move'):self.window.write_failed=True
                raise
        return call


def asset_hashes(directory):
    directory=Path(directory).resolve(strict=True)
    if not (directory/'index.html').is_file():raise ValueError('position_web_build_missing')
    return {str(p.resolve()):single.sha(p) for p in sorted(directory.rglob('*')) if p.is_file()}


def current_survey(p):
    # A preview may use historical logs. A live trial requires a new, local,
    # same-day readonly run made with this specific application tree.
    from scripts import real_robot_readonly_kinematics as read
    report=json.loads(p['reference_survey'].read_bytes())
    admission=json.loads(p['reference_admission'].read_bytes())
    scope=admission['scope']
    completed=datetime.fromisoformat(report['completed_utc'].replace('Z','+00:00'))
    started=datetime.fromisoformat(admission['started_utc'].replace('Z','+00:00'))
    now=datetime.now(UTC)
    return (started.tzinfo is not None and completed.tzinfo is not None
        and started<=completed<=now and started.astimezone().date()==now.astimezone().date()
        and report.get('native_sdk_init_entered') is True and report.get('native_sdk_connect_entered') is True
        and all(report[k]['state']=='IDLE' for k in ('initial','final'))
        and scope['runtime_hashes']==read.runtime_hashes()
        and p['reference_survey'].is_relative_to((ROOT/'.tmp').resolve())
        and Path(scope['output']).resolve()==p['reference_survey'].parent)

def preview(p,web_directory):
    policy=single.position_arrival_policy('coarse_grasp')
    runtime=dict(p['runtime_hashes']);runtime['scripts/run_finite_position_web.py']=single.sha(Path(__file__))
    arm_sweep=p.get('arm_sweep',False)
    row=dict(schema=1,scope='bounded_real_xr_arm_sweep' if arm_sweep else 'bounded_web_finite_position_and_gripper',
        target_ip=p['settings'].ip,
        host='127.0.0.1',port=8769,output=str(p['output']),runtime='LEBAI',
        authorization_expires_utc=p['authorization_expires_utc'],duration_s=DURATION_NS/1e9,
        cleanup_reserve_s=CLEANUP_NS/1e9,max_connections=1,max_movej_entries=REAL_SWEEP_MAX_STEPS if arm_sweep else MOVE_LIMIT,
        max_claw_entries=0 if arm_sweep else CLAW_LIMIT,max_stop_entries=STOP_LIMIT,max_read_entries=READ_LIMIT,
        input_hashes={**p['input_hashes'],str(COMMON_CONFIG.resolve()):single.sha(COMMON_CONFIG)},
        application_settings_binding=json.loads(json.dumps(asdict(effective_settings(p)))),
        runtime_hashes=runtime,web_hashes=asset_hashes(web_directory),
        settings_binding=json.loads(json.dumps(asdict(p['settings']))),model_sha256=p['model'].model_sha256,
        sdk_binary_sha256=single.identity.SDK_SHA,arrival_policy=asdict(policy),step_m=.002,
        input_freshness_ms=100,feedback_freshness_ms=100,movej_reply_ms=200,planning_s=1,
        held_limit_s=10,held_step_limit=1 if arm_sweep else 10,completion_s=5,prepare_timeout_s=None if arm_sweep else 60,
        prepare_tolerance_deg=math.degrees(.001) if arm_sweep else .1,
        prepare_speed_radps=None if arm_sweep else .05,prepare_acceleration_radps2=None if arm_sweep else .2,
        normal_release='finish_current_step_no_next_target',unlock_moves=False,
        planning_boundary_rejection='zero_write_hold_requires_release',
        snapshot_read_policy='owned_connection_and_six_fields_parallel',
        stop_snapshot_read_policy='connection_then_serial_fields',snapshot_total_timeout_ms=300,
        prepare_requires_separate_button=True,prepare_preliminary_stop=not arm_sweep,
        vr_enabled=p.get('allow_vr',False),
        pitch_enabled=p.get('allow_pitch',False),pitch_frame='tool_local_x',pitch_step_deg=.5,pitch_range_deg=20,
        combined_step_m=.001,combined_pitch_step_deg=.25,
        progressive_gripper=not arm_sweep,home_enabled=False,
        **(dict(arm_sweep=True,sweep_gain=1.,sweep_execution='one_audited_movej_at_a_time',
            xr_session_modes=['immersive-vr','immersive-ar'],
            prepare_moves=False,estimated_move_duration_s=REAL_SWEEP_ESTIMATED_DURATION_S,
            sweep_axes='joint_one_radius_height',sweep_workspace='site_startup_tcp_box',
            headset_heartbeat_ms=100,
            planning_scope_check='live_scope_on_reads_full_identity_before_native_movej',
            planning_min_moving_samples=2,
            input_gap_policy='known_idle_zero_write_hold_requires_release',
            physical_clearance='onsite_confirmation_required_for_arm_tool_and_gripper_path') if arm_sweep else {}),
        tool_spin_enabled=False,automatic_retry=False,automatic_resume=False,
        stop_limits_ms=[200,300,500],motion_time_stop_verified=False,hardware_verified=False,
        motion_authorized=False,requires_fresh_onsite_authorization=True,
        runtime_policy='full_sha_before_connect_metadata_before_write',
        metadata_preserving_tampering_detected_at_write=False)
    if p.get('continuous_sweep',False):
        row.update(scope='bounded_real_xr_towardj_sweep',continuous_sweep=True,
            sweep_execution='shared_towardj_latest_target',
            startup_ready_pose_required=False,prepare_ready_policy='verify_saved_ready_on_prepare',
            duration_s=None,max_read_entries=None,max_movej_entries=0,max_towardj_entries=None,
            max_control_sessions=1,session_end='owner_disconnect_with_existing_stop_cleanup',
            stop_limits_ms=[int(CONTINUOUS_SWEEP_STOP_RPC_TIMEOUT_S*1000),300,500],
            stop_snapshot_read_policy='connection_then_six_fields_parallel',
            control_clock='time.perf_counter_ns',feedback_read_lead_ms=SWEEP_FEEDBACK_LEAD_NS/1e6,
            feedback_read_lead_limit_ms=SWEEP_MAX_FEEDBACK_LEAD_NS/1e6,
            sweep_target_min_delta_m=SWEEP_TARGET_DELTA_M,
            sweep_aligned_intent_min_delta_m=SWEEP_FINE_TARGET_DELTA_M,
            held_limit_s=None,held_step_limit=None,
            normal_release='finish_last_accepted_target_no_next_target',
            release_stationary_offset_max_m=SWEEP_SETTLED_OFFSET_M,
            release_stationary_joint_max_deg=math.degrees(SWEEP_SETTLED_JOINT_RAD),
            sweep_workspace='site_tcp_box_and_front_half_circle',
            sweep_command_edge_reserve_mm=SWEEP_EDGE_RESERVE_M*1000,
            repeated_stop_policy='same_receipt_fresh_idle_window_after_confirmed_idle_shift',
            planning_scope_check='owned_fresh_feedback_and_full_identity_before_native_towardj',
            max_joint_speed_radps=p['settings'].control.max_joint_speed_radps,
            max_joint_acceleration_radps2=p['settings'].control.max_joint_acceleration_radps2,
            default_joint_speed_radps=min(1.5,p['settings'].control.max_joint_speed_radps),
            default_joint_acceleration_radps2=min(5.,p['settings'].control.max_joint_acceleration_radps2),
            side_lead_mm=18,translation_lead_mm=14)
        for field in ('step_m','planning_s','estimated_move_duration_s','planning_min_moving_samples',
                      'movej_reply_ms'):
            row.pop(field)
        row['towardj_reply_ms']=int(REAL_SWEEP_TOWARDJ_REPLY_TIMEOUT_S*1000)
        if p.get('return_start_q') is not None:
            row.update(max_movej_entries=1,prepare_moves=True,prepare_timeout_s=60,
                       prepare_speed_radps=.05,prepare_acceleration_radps2=.2,prepare_stable_ms=300,
                       prepare_requires_finished_idle=True,prepare_movej_reply_ms=200,
                       prepare_start_q_rad=list(p['return_start_q']),prepare_path_samples=READY_RETURN_PATH_SAMPLES,
                       prepare_start_tolerance_rad=.001,
                       prepare_ready_policy='verify_without_move_if_already_at_ready',
                       prepare_rearm_policy='read_only_after_first_native_return')
    if p.get('prepare_from_current'):
        if not p.get('continuous_sweep') or p.get('record_kinematics') or p.get('return_start_q') is not None:
            raise ValueError('position_current_return_requires_separate_observer_free_scope')
        row.update(max_movej_entries=1,prepare_moves=True,prepare_timeout_s=60,
                   prepare_speed_radps=.05,prepare_acceleration_radps2=.2,prepare_stable_ms=300,
                   prepare_ready_policy='certify_measured_start_on_prepare',
                   prepare_joint_progress='independent_joint_intervals',
                   prepare_tolerance_deg=math.degrees(BOUND_READY_ACTUAL_TOLERANCE_RAD))
    if p.get('operator_confirmed_return'):
        if (not p.get('continuous_sweep') or p.get('record_kinematics') or p.get('prepare_from_current')
                or p.get('return_start_q') is not None or p.get('return_path') is not None):
            raise ValueError('operator_confirmed_return_requires_separate_observer_free_scope')
        row.update(max_movej_entries=None,max_movej_per_prepare=1,max_stop_entries=None,
                   prepare_moves=True,
                   prepare_timeout_s=60,prepare_speed_radps=.05,prepare_acceleration_radps2=.2,
                   prepare_stable_ms=300,prepare_requires_finished_idle=True,prepare_movej_reply_ms=200,
                   prepare_stop_verification_ms=OPERATOR_RETURN_STOP_VERIFICATION_NS//1_000_000,
                   prepare_ready_policy='verify_without_move_if_already_at_ready',
                   prepare_path_confirmation='operator_confirms_clearance_on_second_a',
                   prepare_path_planning='controller_joint_move_without_grip_tcp_box',
                   prepare_rearm_policy='new_unlock_and_prepare_after_verified_stop',
                   prepare_tolerance_deg=math.degrees(BOUND_READY_ACTUAL_TOLERANCE_RAD),
                   prepare_target_tolerance_rad=.001,prepare_stable_joint_drift_rad=BOUND_READY_STABLE_DRIFT_RAD,
                   prepare_rest_speed_radps=BOUND_READY_REST_SPEED_RADPS)
    if (path:=p.get('return_path')) is not None:
        if row.get('max_movej_entries')!=1 or p.get('record_kinematics',False):
            raise ValueError('ready_return_path_requires_preparation_without_observer')
        row.update(prepare_return_path=dict(start_q_rad=list(path.start),target_q_rad=list(path.target),
            model_sha256=path.model_sha256,tcp_min_m=list(path.tcp_min_m),tcp_max_m=list(path.tcp_max_m),
            joint_tolerance_rad=READY_RETURN_PATH_JOINT_TOLERANCE_RAD,tcp_padding_m=READY_RETURN_PATH_TCP_PADDING_M,
            joint_progress='independent_joint_intervals' if path.certified_cells else 'common_fraction',
            certified_cells=path.certified_cells),
            prepare_tolerance_deg=math.degrees(BOUND_READY_ACTUAL_TOLERANCE_RAD),
            prepare_target_tolerance_rad=.001,prepare_stable_joint_drift_rad=BOUND_READY_STABLE_DRIFT_RAD,
            prepare_rest_speed_radps=BOUND_READY_REST_SPEED_RADPS)
        if path.certified_cells:
            row.pop('prepare_path_samples')
    if p.get('record_kinematics',False):
        if not p.get('continuous_sweep',False):
            raise ValueError('kinematics_observer_requires_continuous_sweep')
        from scripts.sweep_kinematics_capture import INTERVAL_MS, MAX_SAMPLES
        source='scripts/sweep_kinematics_capture.py'
        runtime[source]=single.sha(ROOT/source)
        row.update(max_connections=2,kinematics_observer=dict(source='kin_data_subscription',
            max_connections=1,max_actuator_writes=0,requested_interval_ms=INTERVAL_MS,
            max_samples=MAX_SAMPLES,sample_clock='host_receive_perf_counter_ns',
            output_file='sweep-kinematics.jsonl'))
    if p.get('grasp_controls',False):
        if not p.get('continuous_sweep',False) or p.get('record_kinematics',False):
            raise ValueError('grasp_controls_require_continuous_sweep_without_observer')
        force=p['settings'].gripper.max_force_percent
        if not 0<force<=GRASP_CLAW_FORCE_LIMIT:
            raise ValueError('position_grasp_claw_force_outside_scope')
        row.update(grasp_poses=['side','top'],grasp_pose_method='validated_fixed_tcp_movel',
                   max_movel_entries=GRASP_POSE_LIMIT,progressive_gripper=True,max_claw_entries=CLAW_LIMIT,
                   max_claw_force_percent=force,grasp_claw_mode='serialized_after_arm_settled',
                   claw_reply_timeout_ms=None,claw_reply_policy='wait_for_receipt_until_stop_or_disconnect',
                   tool_spin_enabled=True)
    if p.get('ar60'):
        if not (p.get('continuous_sweep') and p.get('operator_confirmed_return') and p.get('grasp_controls')
                and not p.get('record_kinematics') and Path(web_directory).resolve()==(ROOT/'web/dist').resolve()):
            raise ValueError('ar60_scope')
        from app.control.docker_grasp_session import SEND_PERIOD_NS
        from app.control.ar60 import FAST,FINE,JOINT_ONE_BOUND
        source='scripts/run_ar60_smooth.py'
        runtime[source]=single.sha(ROOT/source)
        from scripts.check_ar60_release import release_id
        runtime['scripts/check_ar60_release.py'] = single.sha(Path(__file__).with_name('check_ar60_release.py'))
        assets = {Path(name).relative_to(ROOT.resolve()).as_posix(): digest
                  for name, digest in row['web_hashes'].items()}
        row['ar60_release_id'] = release_id({**runtime, **assets})
        row.update(lead_profile=PROFILE,side_lead_mm=round(1000*FAST),
            return_monitor_after_receipt_ms=AR60_RETURN_MONITOR_NS//1_000_000,
            confirmed_stop_regrip_radps=BOUND_READY_REST_SPEED_RADPS,
            fine_side_lead_mm=round(1000*FINE),fine_translation_lead_mm=14,
            translation_lead_mm=60,mixed_side_max_mm=60,
            distance_taper_start_mm=25,distance_taper_end_mm=130,
            sustained_fresh_grip_catchup=True,smooth_transition=True,
            lateral_transfer_mm=95,short_reversal_window=False,
            reverse_policy='single_brake_anchor_while_grip_held',speed_brake=True,distance_taper=True,
            extended_j1_only=True,standard_joint_limit_rad=.10,
            extended_j1_limit_rad=JOINT_ONE_BOUND,plan_period_ms=SEND_PERIOD_NS//1_000_000,
            dynamic_60_survey_current=current_survey(p),experimental_handoff=False)
    return row


def approve(p,row,approved,expected_hash,expires,confirm):
    """Pure validation; no SDK import, server startup, connection or writes."""
    expiry=datetime.fromisoformat(expires.replace('Z','+00:00'));now=datetime.now(UTC)
    confirmation=CONFIRM_CONTINUOUS if p.get('continuous_sweep',False) else CONFIRM
    if p.get('return_start_q') is not None:
        confirmation=CONFIRM_CONTINUOUS_RETURN
    if row.get('prepare_return_path'):
        confirmation+=BOUND_RETURN_CONFIRM_SUFFIX
    if p.get('prepare_from_current'):
        confirmation=CONFIRM_CONTINUOUS_RETURN+'_FROM_MEASURED_START'
    if p.get('operator_confirmed_return'):
        confirmation=OPERATOR_RETURN_CONFIRM
    if row.get('kinematics_observer'):
        confirmation+=OBSERVER_CONFIRM_SUFFIX
    if row.get('grasp_poses'):
        confirmation+=GRASP_CONFIRM_SUFFIX
    if p.get('ar60'):
        if not row.get('dynamic_60_survey_current') or not current_survey(p):
            raise ValueError('new_ar60_readonly_required')
        from scripts.check_ar60_release import require_release
        require_release(ROOT, row['ar60_release_id'])
        confirmation+='_AR60_SPATIAL_SMOOTH_V1'
    if (confirm!=confirmation or expiry.utcoffset()!=timedelta(0)
            or not now<expiry<=now+timedelta(minutes=10)
            or expires!=row['authorization_expires_utc']):raise ValueError('position_web_approval_expired')
    approved=Path(approved).resolve(strict=True)
    if single.sha(approved)!=expected_hash or json.loads(approved.read_bytes())!=row:
        raise ValueError('position_web_preview_mismatch')
    paths={**row['input_hashes'],**{str(ROOT/k):v for k,v in row['runtime_hashes'].items()},
        **row['web_hashes'],str(approved):expected_hash}
    # Prepare path objects once. Only the names are reused, never their stat results.
    bound_paths=tuple(map(Path,paths))
    before=single.metadata(bound_paths)
    if any(single.sha(path)!=value for path,value in paths.items()) or single.metadata(bound_paths)!=before:
        raise ValueError('position_web_sources_changed')
    def identity_check():
        if single.metadata(bound_paths)!=before:raise ValueError('position_web_identity_changed')
    return identity_check


def effective_settings(p):
    from dataclasses import replace
    from app.config import Settings
    return replace(Settings.load(COMMON_CONFIG),backend='lebai',lebai=p['settings'],segmented_target=None,
        transactional_target=None)


def create_web_app(p,web_directory,window,client_factory):
    from app.main import create_app
    from fastapi.staticfiles import StaticFiles
    settings=effective_settings(p)
    async def factory(ip):
        if ip!=p['settings'].ip:raise ValueError('position_web_target_changed')
        window.entry('connect')
        client=await client_factory(ip)
        window.check()
        return WindowClient(client,window)
    app=create_app(settings=settings,client_factory=factory,backend_label='LEBAI',
        real_finite_position=True,real_position_authorize=window.check,real_position_model=p['model'],
        real_position_vr=p.get('allow_vr',False),real_position_pitch=p.get('allow_pitch',False),
        real_position_arm_sweep=p.get('arm_sweep',False),
        real_position_continuous_sweep=p.get('continuous_sweep',False),
        real_position_grasp_controls=p.get('grasp_controls',False))
    if p.get('ar60'):
        if not (p.get('continuous_sweep') and p.get('grasp_controls') and p.get('operator_confirmed_return')
                and not p.get('record_kinematics')):
            raise ValueError('ar60_scope')
        app.state.ar60_enabled=True
    @app.get('/control/identity')
    async def control_identity():
        control=app.state.control
        backend=app.state.backend
        return dict(runtime='LEBAI',target_strategy='finite_position_web',hardware_verified=False,
            **({'ar60_release_id':p['ar60_release_id'],'lead_profile':PROFILE,'side_lead_mm':60,'translation_lead_mm':60,'plan_period_ms':100,'kinematics_subscription':False,
                'return_monitor_after_receipt_ms':AR60_RETURN_MONITOR_NS//1_000_000,
                'confirmed_stop_regrip_radps':BOUND_READY_REST_SPEED_RADPS}
               if getattr(backend,'ar60_enabled',False) else {}),
            arm_sweep=p.get('arm_sweep',False),
            continuous_sweep=p.get('continuous_sweep',False),
            grasp_controls=p.get('grasp_controls',False),
            vr_enabled=p.get('allow_vr',False),
            pitch_enabled=p.get('allow_pitch',False),
            motion_time_stop_verified=False,normal_release=('finish_last_accepted_target_no_next_target'
                if p.get('continuous_sweep',False) else 'finish_current_step_no_next_target'),
            remaining_s=(None if window.duration_ns is None
                else max(0,(window.duration_ns-(window.clock()-window.started))/1e9)),
            session_owned=app.state.teleop_owner is not None,control_mode=control.mode.value,
            control_fault=control._fault,latched_fault=backend._latched_fault,
            native_entries=dict(window.native_entries),budget_entries=dict(window.entries),home_enabled=False)
    if p.get('continuous_sweep',False):
        app.state.real_control_session_ended=asyncio.Event()
        from app.api.sweep_settings import install_sweep_settings
        from app.control.real_arm_sweep import ar_sweep_bounds
        install_sweep_settings(app,'/control/sweep-settings',
            lambda backend:(backend.sweep_accelerations,backend.sweep_joint_speeds),
            ar_tcp_bounds=ar_sweep_bounds(settings.lebai,p['model']))
    app.mount('/',StaticFiles(directory=web_directory,html=True),name='bounded-real-finite-position')
    return app


async def run_server_window(server,window,*,session_ended=None):
    """Wait for session end, then bound cleanup of cancellation-resistant jobs."""
    task=asyncio.create_task(server.serve(),name='bounded-real-web-server')
    end_waiter=None
    try:
        if window.duration_ns is None:
            if session_ended is None:raise ValueError('position_web_session_end_required')
            end_waiter=asyncio.create_task(session_ended.wait(),name='real-web-owner-ended')
            done,_=await asyncio.wait({task,end_waiter},return_when=asyncio.FIRST_COMPLETED)
            remaining=CLEANUP_NS/1e9
        else:
            remaining=max(0,(window.duration_ns-(window.clock()-window.started))/1e9)
            done,_=await asyncio.wait({task},timeout=remaining)
            remaining=max(0,(window.duration_ns+CLEANUP_NS-(window.clock()-window.started))/1e9)
        if task in done:
            await task
            return dict(cleanup_unresolved=False)
        server.should_exit=True
        done,_=await asyncio.wait({task},timeout=remaining)
        if done:
            await task
            return dict(cleanup_unresolved=False)
        task.cancel()
        return dict(cleanup_unresolved=True,native_connection_release_verified=False)
    finally:
        if end_waiter is not None and not end_waiter.done():end_waiter.cancel()
        if not task.done():
            server.should_exit=True
            if not task.cancelling():task.cancel()


async def serve(p,row,args):
    import uvicorn
    check=approve(p,row,args.approved_preview,args.expected_preview_sha256,args.expires_utc,args.confirm)
    if single.existing_rpc_connections()!=0:raise ValueError('position_web_existing_rpc')
    module=single.load_sdk()  # verified SDK identity, no initialization until approved factory
    check()
    expiry=datetime.fromisoformat(args.expires_utc)
    if datetime.now(UTC)>=expiry:raise ValueError('position_web_approval_expired')
    p['output'].mkdir(parents=True,exist_ok=False)
    (p['output']/'admission.json').write_text(json.dumps(row,indent=2),encoding='utf-8')
    return_start=p.get('return_start_q')
    window=WebWindow(check,arm_sweep=p.get('arm_sweep',False),continuous_sweep=p.get('continuous_sweep',False),
        prepare_return=None if return_start is None else (return_start,p['settings'].teleop_ready_q),
        prepare_return_path=p.get('return_path'),
        prepare_current_target=p['settings'].teleop_ready_q
            if p.get('prepare_from_current') or p.get('operator_confirmed_return') else None,
        grasp_controls=p.get('grasp_controls',False),
        operator_confirmed_return=p.get('operator_confirmed_return',False))
    observer=None
    observer_stop=None
    observer_status=None
    async def connect(ip):
        nonlocal observer,observer_stop,observer_status
        single.identity.require_execution_runtime();window.check()
        if datetime.now(UTC)>=expiry:raise ValueError('position_web_approval_expired')
        module.init();window.check()
        if datetime.now(UTC)>=expiry:raise ValueError('position_web_approval_expired')
        window.native_entries['connect']+=1
        native=await module.connect(ip,False)
        if row.get('kinematics_observer') and datetime.now(UTC)<expiry:
            window.check()
            from multiprocessing import get_context
            from scripts.sweep_kinematics_capture import record_from_approved_launcher
            context=get_context('spawn')
            observer_stop=context.Event()
            observer=context.Process(target=record_from_approved_launcher,daemon=True,
                args=(ip,p['output']/'sweep-kinematics.jsonl',observer_stop,expiry))
            try:
                observer.start()
                observer_status='started'
            except OSError:
                observer=None
                observer_status='start_failed'
        return native
    if p.get('ar60'):
        p['ar60_release_id'] = row['ar60_release_id']
    app=create_web_app(p,args.web_directory,window,connect)
    shutdown_grace=CONTINUOUS_SWEEP_STOP_CLEANUP_GRACE_S if window.continuous_sweep else 1
    server=uvicorn.Server(uvicorn.Config(app,host='127.0.0.1',port=8769,log_level='info',
        timeout_graceful_shutdown=shutdown_grace))
    report=dict(cleanup_unresolved=True)
    try:report=await run_server_window(server,window,
        session_ended=getattr(app.state,'real_control_session_ended',None))
    finally:
        if observer is not None:
            observer_stop.set()
            await asyncio.to_thread(observer.join,1.)
            if observer.is_alive():
                observer.terminate()
                await asyncio.to_thread(observer.join,1.)
                observer_status='termination_pending' if observer.is_alive() else 'terminated_on_cleanup'
            else:
                observer_status='exited' if observer.exitcode==0 else 'exited_with_error'
        backend=getattr(app.state,'backend',None);control=getattr(app.state,'control',None)
        report.update(native_entries=dict(window.native_entries),budget_entries=dict(window.entries),
            write_failed=window.write_failed,hardware_verified=False,
            log_session_dir=getattr(app.state,'log_session_dir',None),
            control_fault=getattr(control,'_fault',None),latched_fault=getattr(backend,'_latched_fault',None),
            motion_unknown=sorted(getattr(getattr(backend,'_motion_calls',None),'unknown_methods',())),
            snapshot_unknown=sorted(getattr(getattr(backend,'_snapshot_calls',None),'unknown_methods',())))
        if row.get('kinematics_observer'):
            report['kinematics_observer_status']=observer_status or 'not_started'
            if observer_status=='termination_pending':report['cleanup_unresolved']=True
            status_path=p['output']/'sweep-kinematics.status.json'
            try:
                report['kinematics_capture_result']=json.loads(status_path.read_text(encoding='utf8'))
            except (OSError,ValueError):
                report['kinematics_capture_result']=None
        (p['output']/'web-result.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    return report


def parser():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('config','reference-survey','ready-pose','output'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--web-directory',type=Path,default=ROOT/'web/dist')
    p.add_argument('--execute',action='store_true')
    p.add_argument('--allow-vr',action='store_true',help='Include VR input in the independently approved session scope')
    p.add_argument('--allow-pitch',action='store_true',help='Include tool-local pitch in the independently approved session scope')
    sweep=p.add_mutually_exclusive_group()
    sweep.add_argument('--arm-sweep',action='store_true',help='Select the archived finite-step XR diagnostic profile')
    sweep.add_argument('--continuous-sweep',action='store_true',help='Select the shared towardj XR sweep with a real site scope')
    p.add_argument('--prepare-to-ready',action='store_true',help='Include one explicit return on the preparation request')
    p.add_argument('--prepare-from-current',action='store_true',
                   help='Certify one return from the measured pose on the second AR A press')
    p.add_argument('--operator-confirmed-ready-return',action='store_true',
                   help='Use the second AR A press to confirm clearance and request one saved-ready movej')
    p.add_argument('--bind-ready-return-path',action='store_true',help='Bind an independent path for the one preparation move')
    p.add_argument('--independent-return-progress',action='store_true',
                   help='Certify independent joint progress in the bound return interval')
    p.add_argument('--record-kinematics',action='store_true',help='Include a separately approved read-only kinematics subscription')
    p.add_argument('--grasp-controls',action='store_true',help='Include independently approved claw, tool spin and grasp poses')
    p.add_argument('--approved-preview',type=Path);p.add_argument('--expected-preview-sha256')
    p.add_argument('--expires-utc');p.add_argument('--confirm')
    return p


def main(argv=None,*,ar60=False):
    cli=parser()
    args=cli.parse_args(argv)
    arm_sweep=args.arm_sweep or args.continuous_sweep
    if arm_sweep and args.allow_pitch:
        cli.error('sweep profiles use the saved ready-pose tool orientation')
    if args.prepare_to_ready and not args.continuous_sweep:
        cli.error('--prepare-to-ready requires --continuous-sweep')
    if args.prepare_from_current and (not args.continuous_sweep or args.prepare_to_ready or args.record_kinematics):
        cli.error('--prepare-from-current requires --continuous-sweep without a fixed return or subscription')
    if args.operator_confirmed_ready_return and (not args.continuous_sweep or args.record_kinematics
            or args.prepare_to_ready or args.prepare_from_current):
        cli.error('--operator-confirmed-ready-return requires --continuous-sweep without another return or subscription')
    if args.bind_ready_return_path and (not args.prepare_to_ready or args.record_kinematics):
        cli.error('--bind-ready-return-path requires --prepare-to-ready and no kinematics subscription')
    if args.independent_return_progress and not args.bind_ready_return_path:
        cli.error('--independent-return-progress requires --bind-ready-return-path')
    if args.record_kinematics and not args.continuous_sweep:
        cli.error('--record-kinematics requires --continuous-sweep')
    if args.grasp_controls and (not args.continuous_sweep or args.record_kinematics):
        cli.error('--grasp-controls requires --continuous-sweep and no kinematics subscription')
    p=single.prepare(args.config,args.reference_survey,args.ready_pose,args.output,
        expires=args.expires_utc,arrival_policy='coarse_grasp',continuous_sweep=args.continuous_sweep,
        prepare_to_ready=args.prepare_to_ready,bind_ready_return=args.bind_ready_return_path,
        independent_return_progress=args.independent_return_progress)
    p['allow_vr']=args.allow_vr or arm_sweep
    p['allow_pitch']=args.allow_pitch
    p['arm_sweep']=arm_sweep
    p['continuous_sweep']=args.continuous_sweep
    p['prepare_from_current']=args.prepare_from_current
    p['operator_confirmed_return']=args.operator_confirmed_ready_return
    p['record_kinematics']=args.record_kinematics
    p['grasp_controls']=args.grasp_controls
    p['ar60']=ar60
    row=preview(p,args.web_directory)
    if args.execute and ar60 and not row['dynamic_60_survey_current']:
        raise ValueError('new_ar60_readonly_required')
    if not args.execute:print(json.dumps(row,indent=2));return 0
    if not all((args.approved_preview,args.expected_preview_sha256,args.expires_utc,args.confirm)):
        raise ValueError('position_web_explicit_approval_required')
    # Validate before any server or SDK side effects.
    approve(p,row,args.approved_preview,args.expected_preview_sha256,args.expires_utc,args.confirm)
    from app.commissioning.qpc_event_loop import new_qpc_loop
    loop=new_qpc_loop();task=loop.create_task(serve(p,row,args));interrupted=False
    try:report=loop.run_until_complete(task)
    except KeyboardInterrupt:
        interrupted=True;task.cancel()
        try:loop.run_until_complete(asyncio.wait({task},timeout=5.))
        except KeyboardInterrupt:pass
        report=dict(cleanup_unresolved=True,interrupted=True,native_connection_release_verified=False)
    finally:pending=single.close_loop_bounded(loop)
    report.update(pending_tasks_at_process_exit=pending)
    (p['output']/'web-result.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    return 130 if interrupted else 2 if (pending or report.get('cleanup_unresolved') or report.get('control_fault')
        or report.get('latched_fault') or report.get('write_failed')) else 0


if __name__=='__main__':raise SystemExit(main())
