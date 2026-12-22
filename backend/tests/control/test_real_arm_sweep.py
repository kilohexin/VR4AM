import asyncio
import math

import pytest
from scipy.spatial.transform import Rotation

from app.control.real_arm_sweep import ArmSweepGoal
from app.api.teleop_ws import _parse_message
from app.control.robot_control import LatestVRFrame, RobotControl
from app.recording.noop import NoopRecorder
from app.schemas.messages import TeleopMode, VRFrame
from tests.robots.test_finite_position_web import make


def test_real_sweep_software_edge_keeps_reserve_and_accepts_tangent_and_retreat():
    from app.control.real_arm_sweep import SiteArmSweepWorkspace

    ready=(-.55,0.,.12)
    floor=-.08
    workspace=SiteArmSweepWorkspace(ready,0.,(-.85,-.8,floor),(.05,.8,.35),
                                    use_site_box=True,edge_reserve_m=.004)
    down=(0.,0.,-.5)
    boundary=workspace.advance(ready,(0.,0.,0.),down)
    assert boundary[2]==pytest.approx(floor+.004) and workspace.at_limit(boundary)
    # Simulate the measured finite target overrunning the soft floor by 2.264 mm.
    measured=(*boundary[:2],boundary[2]-.002264)
    assert workspace.contains_feedback(measured)
    assert not workspace.contains_feedback((*measured[:2],floor-.000001))
    assert workspace.advance(measured,(0.,0.,0.),down)==measured
    slide=workspace.advance(boundary,down,(.07,0.,-.6))
    assert slide[2]==boundary[2] and math.dist(slide,boundary)>.03
    target=workspace.next_target(slide,measured,.014)
    assert target[2]>=measured[2] and math.dist(target,measured)<=.014
    retreat=workspace.advance(slide,(.07,0.,-.6),(.07,0.,-.59))
    assert retreat[2]==pytest.approx(slide[2]+.01)


def test_real_sweep_retains_combined_tangent_on_side_face():
    from app.control.real_arm_sweep import SiteArmSweepWorkspace

    workspace=SiteArmSweepWorkspace((-.55,0.,.12),0.,(-.85,-.85,-.08),(.05,.85,.35),
                                    use_site_box=True,edge_reserve_m=.004)
    start=(-.846,.4,.12)
    goal=(-.846,.32,.12)
    turn=workspace.heading(goal)-workspace.heading(start)
    reach=math.hypot(*goal[:2])-math.hypot(*start[:2])
    result=workspace.advance(start,(0.,0.,0.),(turn,reach,0.))
    assert result==pytest.approx(goal)


def test_bound_return_can_certify_independent_controller_joint_progress():
    from dataclasses import replace
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.real_arm_sweep import bind_ready_return_path
    from tests.robots.test_finite_position_web import profile

    settings,_,_=profile()
    q=(0.,-.7854,1.5708,-.7854,1.57,0.)
    start=(.08,q[1]+.08,*q[2:])
    model=MdhPositionModel.from_settings(settings)
    center,_=model.forward(q)
    settings=replace(settings,teleop_ready_q=q,startup_tcp_min_m=tuple(x-.15 for x in center),
                     startup_tcp_max_m=tuple(x+.15 for x in center))
    asymmetric=(q[0],start[1],*q[2:])
    synchronized=bind_ready_return_path(settings,model,start)
    assert not synchronized.contains_joints(asymmetric)
    independent=bind_ready_return_path(settings,model,start,independent_progress=True)
    assert independent.contains_joints(asymmetric) and independent.certified_cells>0
    assert not independent.contains_joints((q[0]-.01,*asymmetric[1:]))
    too_narrow=replace(settings,startup_tcp_min_m=tuple(x-.001 for x in center),
                       startup_tcp_max_m=tuple(x+.001 for x in center))
    with pytest.raises(ValueError,match='ready_return_independent_progress_outside_workspace'):
        bind_ready_return_path(too_narrow,model,start,independent_progress=True)


@pytest.mark.parametrize("case", ["stable", "recorded_release_offset", "encoder_step", "encoder_step_close",
                                  "encoder_step_drifting", "encoder_step_close_drifting", "foreign_task",
                                  "wrong_target", "over_limit", "joint_limit", "drifting", "moving", "held"])
async def test_continuous_release_requires_owned_stable_endpoint_for_small_offset(case):
    from types import SimpleNamespace
    from app.control.real_arm_sweep import RealTowardJSweepSession
    from app.schemas.messages import BackendState, Pose

    session = object.__new__(RealTowardJSweepSession)
    session.motion_id = 17
    session.gate = SimpleNamespace(released=case != "held")
    now = 0
    session.clock = lambda: now
    q = (0.,)*6
    target = Pose(p=(0., 0., 0.), q=(0., 0., 0., 1.))
    diagnostics = []
    session.adapter = SimpleNamespace(_schedule_sdk_diagnostic=diagnostics.append)
    session.binding = SimpleNamespace(generation=1)

    async def snapshot(*, following=False):
        nonlocal now
        now += 100_000_000
        offset = .0051 if case == "over_limit" else .004
        if "close" in case:
            offset = .0005
        if case.endswith("drifting"):
            offset += .00014*((now//100_000_000)%2)
        joint = .005364 if case == "recorded_release_offset" else math.radians(.36 if case == "joint_limit" else .24)
        if case == "recorded_release_offset":
            offset = .003971
        return SimpleNamespace(actual_tcp=Pose(p=(offset, 0., 0.), q=target.q),
            actual_q=(joint, *q[1:]), target_q=(.001, *q[1:]) if case == "wrong_target" else q,
            actual_qd=(.03, *q[1:]) if case == "moving"
                else (.009587379924285258, *q[1:]) if case.startswith("encoder_step") else q,
            target_qd=q, captured_ns=now, robot_state=BackendState.IDLE,
            running_motion=None, raw_running_motion=18 if case == "foreign_task" else 17,
            motion_state="FINISHED", estop=None)

    session.snapshot = snapshot
    if case in ("stable", "recorded_release_offset", "encoder_step", "encoder_step_close"):
        await session.settle(target, timeout=.4, goal_joints=q)
        assert now == 300_000_000
        if case == "encoder_step_close":
            assert not diagnostics
        else:
            assert diagnostics[0]["kind"] == "real_sweep_settled_offset"
            assert diagnostics[0]["position_error_m"] == pytest.approx(.003971 if case == "recorded_release_offset" else .004)
    else:
        with pytest.raises(ValueError, match="grasp_arrival_timeout"):
            await session.settle(target, timeout=.4, goal_joints=q)
        assert not diagnostics


@pytest.mark.parametrize('slow_age_ms', [225, 301])
async def test_real_release_discards_known_old_feedback_without_using_it_for_stability(slow_age_ms):
    from types import SimpleNamespace
    from app.control.real_arm_sweep import RealTowardJSweepSession
    from app.schemas.messages import BackendState, Pose

    session = object.__new__(RealTowardJSweepSession)
    session.check = lambda: None
    session.gate = SimpleNamespace(released=True)
    session.motion_id = 17
    session.binding = SimpleNamespace(generation=1)
    session.owned = {17}
    now = 0
    session.clock = lambda: now
    q = (0.,)*6
    target = Pose(p=(0., 0., 0.), q=(0., 0., 0., 1.))
    session.grasp_pose = 'side'
    session._grasp_switch_feedback = None
    session.workspaces = {'side': SimpleNamespace(contains_feedback=lambda _: True)}
    session._check_feedback_rates = lambda _: None
    session._publish_follow_sample = lambda _: None
    ages = iter((20, 20, slow_age_ms, 20, 20, 20))
    captured = []

    async def read_snapshot(*, read_purpose):
        nonlocal now
        assert read_purpose == 'position_progress'
        now += 100_000_000
        stamp = now
        captured.append(stamp)
        now += next(ages)*1_000_000
        return SimpleNamespace(actual_tcp=target, target_tcp=target, actual_q=q, target_q=q, actual_qd=q,
            target_qd=q, captured_ns=stamp, robot_state=BackendState.IDLE,
            running_motion=None, raw_running_motion=17, motion_state='FINISHED', estop=None)

    session.adapter = SimpleNamespace(_read_snapshot=read_snapshot,
        position_model=SimpleNamespace(forward=lambda _: (target.p, target.q)),
        _snapshot_read_timeout_ns=lambda _: 300_000_000, _schedule_sdk_diagnostic=lambda _: None)

    if slow_age_ms == 225:
        await session.settle(target, timeout=1.5, goal_joints=q)
        # Three fresh observations after the known slow one must supply an
        # entirely new 200 ms stability window.
        assert len(captured) == 6
    else:
        with pytest.raises(ValueError, match='grasp_feedback_expired'):
            await session.settle(target, timeout=1.5, goal_joints=q)
        assert len(captured) == 3


def test_continuous_site_workspace_clips_each_axis_and_retreats_without_dead_zone():
    from app.control.real_arm_sweep import SiteArmSweepWorkspace
    center = (-.55, -.10, .30)
    region = SiteArmSweepWorkspace(center, 0.,
        (-.56, -.11, .29), (-.54, -.09, .31))
    edge = region.advance(center, (0., 0., 0.), (.1, 0., 0.))
    assert region.at_limit(edge)
    slide = region.advance(edge, (.1, 0., 0.), (.15, 0., .005))
    assert slide[:2] == pytest.approx(edge[:2]) and slide[2] > edge[2]
    retreat = region.advance(slide, (.15, 0., .005), (.145, 0., .005))
    assert math.dist(retreat, slide) > .002
    assert region.contains_feedback(retreat) and not region.contains_feedback((-.55, -.12, .30))


def test_continuous_site_workspace_uses_site_box_instead_of_simulator_radius_and_height():
    from app.control.real_arm_sweep import SiteArmSweepWorkspace

    center = (-.55, -.1, .30)
    region = SiteArmSweepWorkspace(center, 0., (-.80, -.8, .05), (.8, .8, .55),
                                   use_site_box=True)
    goal = region.advance(center, (0.,)*3, (0., .09, .20))
    assert math.hypot(*goal[:2]) - math.hypot(*center[:2]) == pytest.approx(.09)
    assert goal[2] == pytest.approx(.50)
    raised = region.advance(goal, (0., .09, .20), (0., .09, .35))
    assert raised[2] == pytest.approx(.55)
    turned = region.advance(raised, (0., .09, .35), (2., .09, .45))
    assert region.heading(turned) == pytest.approx(math.pi/2)
    assert turned[2] == pytest.approx(.55)
    retreated = region.advance(turned, (2., .09, .45), (1.98, .09, .43))
    assert region.heading(retreated) == pytest.approx(math.pi/2-.02)
    assert retreated[2] == pytest.approx(.53)


def test_continuous_yaw_clips_at_first_box_crossing_even_if_endpoint_is_inside():
    from app.control.real_arm_sweep import SiteArmSweepWorkspace

    center = (-.50, .21, .30)
    region = SiteArmSweepWorkspace(center, 0., (-.52, -.6, .10), (.6, .6, .60),
                                   use_site_box=True)
    # The arc passes behind the X face, then re-enters the box.
    end = region.sector.point(.8, math.hypot(*center[:2]), center[2])
    assert region.contains_feedback(end)
    edge = region.advance(center, (0.,)*3, (.8, 0., .01))
    assert edge[0] == pytest.approx(-.52)
    assert edge[2] == pytest.approx(.31)
    slide = region.advance(edge, (.8, 0., .01), (.9, 0., .02))
    assert slide[:2] == pytest.approx(edge[:2])
    assert slide[2] == pytest.approx(.32)
    retreat = region.advance(slide, (.9, 0., .02), (.88, 0., .02))
    assert retreat[0] > edge[0]


def test_continuous_target_can_slide_on_a_rotated_site_face():
    from app.control.real_arm_sweep import SiteArmSweepWorkspace

    region = SiteArmSweepWorkspace((-.5, -.1, .30), .008,
        (-.52, -.6, .10), (.6, .6, .60), use_site_box=True)
    actual = (-.52, -.1, .30)
    goal = region.advance(actual, (0.,)*3, (0., 0., .005))
    target = region.next_target(goal, actual)
    assert region.contains_feedback(target)
    assert target == pytest.approx((-.52, -.1, .305))
    assert not region.contains_feedback((-.520000001, -.1, .305))


def test_rejected_release_does_not_clear_the_shared_hold():
    from types import SimpleNamespace
    from app.control.docker_grasp_session import ArmSweepWorkspace, GraspTrackingSession
    from app.control.finite_position_gate import PositionGate
    from app.control.finite_position_types import PositionIntent

    session = object.__new__(GraspTrackingSession)
    session.check = lambda:None
    session.phase = 'hold'
    session.reason = 'position_input_expired'
    session.grasp_pose = 'side'
    session.workspaces = {'side':ArmSweepWorkspace((-.4, -.1, .2))}
    session.gate = PositionGate(SimpleNamespace(generation=1), clock=lambda:1, diagnostic_limits=False)
    session.gate.offer(PositionIntent('xr-finite-test', 1, 1, 1, 'held', (0.,)*3, sweep=(0.,)*3))
    session.switch = session.worker = None
    with pytest.raises(ValueError, match='position_input_rejected'):
        session.offer(PositionIntent('xr-finite-other', 1, 2, 1, 'release', (0.,)*3))
    assert session.phase == 'hold'
    with pytest.raises(ValueError, match='requires_release'):
        session.offer(PositionIntent('xr-finite-test', 1, 2, 1, 'held', (0.,)*3, sweep=(.1,0.,0.)))


@pytest.mark.parametrize('changing,gap,return_to_ready', [
    (False, None, False), (True, None, False), (True, 'short', False),
    (True, 'unknown_stop', False), (True, None, True),
    (True, 'field_stop_repeat', False),
    (True, 'field_stop_frame', False), (True, 'field_stop_moving', False),
    (True, 'field_stop_stale', False), (True, 'field_stop_binding', False),
    (True, 'field_stop_target', False),
    (True, 'edge_recover', False), (True, 'edge_fault', False),
    (True, 'edge_unknown', False), (True, 'edge_rest_outside', False), (True, 'edge_rest_hard', False),
    (True, 'edge_braking_hard', False), (True, 'edge_braking_page', False), (True, 'edge_combined_rate', False), (True, 'edge_rest_target', False),
    (True, None, 'start_changed'), (True, None, 'tracking_lost'), (True, None, 'unknown_receipt'),
    (True, None, 'late_receipt'), (True, None, 'watchdog_revoked_before_entry'),
    (True, None, 'prepare_revoked_before_entry'),
    (True, None, 'bound_return'), (True, None, 'bound_start_changed'),
    (True, None, 'bound_deviation'), (True, None, 'bound_page_deviation'),
    (True, None, 'bound_post_settle_drift'),
    (True, None, 'bound_independent_progress'),
    (True, None, 'bound_ready_before_return'),
    (True, None, 'bound_rearm'), (True, None, 'bound_rearm_away'),
    (True, None, 'current_return'), (True, None, 'current_ready'),
    (True, None, 'current_outside'), (True, None, 'current_start_changed'),
    (False, None, 'operator_outside'), (False, None, 'operator_ready'),
    (False, None, 'operator_stop'), (False, None, 'operator_stop_late_settle'),
    (False, None, 'operator_watchdog_running_read_timeout'),
    (False, None, 'field_return_poll'), (False, None, 'field_return_111'), (False, None, 'field_return_117'),
    (False, None, 'field_return_132'), (False, None, 'field_return_199'),
    (False, None, 'field_return_200'), (False, None, 'field_return_poll_timeout'),
    (False, None, 'field_return_blind'), (False, None, 'field_return_lost'),
    (False, None, 'field_return_B'), (False, None, 'field_return_before'),
    (False, None, 'field_return_handoff'), (False, None, 'field_return_receipt'),
])
async def test_guarded_real_sweep_runs_the_shared_follower_with_one_continuous_grip(changing, gap, return_to_ready, monkeypatch):
    from dataclasses import asdict, replace
    from time import perf_counter_ns, sleep
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.docker_grasp_session import GraspTrackingSession
    from app.robots.base import BackendCommandError
    from app.robots.finite_position_web import RealFinitePositionAdapter
    from app.robots.lebai_codec import pose_to_lebai
    from app.schemas.messages import Pose
    from scripts.run_finite_position_web import WebWindow, WindowClient
    from tests.robots.finite_position_fixture import PositionClient
    from tests.robots.test_finite_position_web import profile
    from tests.robots.test_lebai_adapter_control import FakeClock

    settings, _, _ = profile()
    # Test the lease against a controlled input timeline, independent of host
    # scheduling load. The worker and web observer still run concurrently.
    clock = FakeClock()
    q = (0., -.7854, 1.5708, -.7854, 1.57, 0.)
    bound_return = isinstance(return_to_ready, str) and return_to_ready.startswith('bound_')
    from_current = return_to_ready in ('current_return', 'current_ready', 'current_outside', 'current_start_changed')
    late_stop_settle = return_to_ready == 'operator_stop_late_settle'
    replay = return_to_ready == 'operator_watchdog_running_read_timeout'
    field_gap_ms = {
        'field_return_poll': 110.9593, 'field_return_111': 110.9593, 'field_return_117': 116.9685,
        'field_return_132': 131.8653, 'field_return_199': 199., 'field_return_200': 200.,
        'field_return_poll_timeout': 201., 'field_return_blind': 205., 'field_return_lost': 111.,
        'field_return_B': 115., 'field_return_before': 112., 'field_return_handoff': 117.,
    }.get(return_to_ready)
    can_bridge = return_to_ready in ('field_return_poll', 'field_return_111', 'field_return_117',
                                    'field_return_132', 'field_return_199', 'field_return_handoff')
    operator_stop = return_to_ready == 'operator_stop' or late_stop_settle or replay or field_gap_ms is not None
    running_status_entered = asyncio.Event()
    operator_return = return_to_ready in ('operator_outside', 'operator_ready', 'field_return_receipt') or operator_stop
    independent = from_current or return_to_ready in ('bound_independent_progress','bound_ready_before_return',
                                      'bound_rearm','bound_rearm_away')
    start_q = (.08 if bound_return else .006, *q[1:]) if return_to_ready else q
    if independent:
        start_q = (start_q[0],start_q[1]+.08,*start_q[2:])
    model = MdhPositionModel.from_settings(settings)
    center, _ = model.forward(q)
    settings = replace(settings, teleop_ready_q=q, startup_tcp_min_m=tuple(x-.01 for x in center),
                       startup_tcp_max_m=tuple(x+.01 for x in center))
    if independent:
        settings = replace(settings,startup_tcp_min_m=tuple(x-.15 for x in center),
                           startup_tcp_max_m=tuple(x+.15 for x in center))
    if changing:
        settings = replace(settings, control=replace(settings.control,
            max_joint_speed_radps=3.14, max_joint_acceleration_radps2=9.42))
    gap_replay = bool(gap and gap.startswith("field_stop_"))
    if bound_return:
        from app.control.real_arm_sweep import bind_ready_return_path, check_ready_return_paths

        if not independent:
            with pytest.raises(ValueError, match='ready_return_path_outside_workspace'):
                check_ready_return_paths(settings, model, (start_q,))

    class Sdk(PositionClient):
        async def movel(self,*args):
            raise AssertionError('unexpected posture change on prepare')
        async def set_claw(self,*args):
            raise AssertionError('unexpected claw change on prepare')
        def __init__(self):
            super().__init__(clock)
            self.model = model
            self.tcp = asdict(settings.expected_tcp)
            self.start = self.goal = start_q
            self.idle_q = (q if return_to_ready=='bound_ready_before_return'
                else q if return_to_ready == 'operator_ready'
                else (.7, *q[1:]) if from_current or operator_return else start_q)
            self.target_times = []
            self.target_perf_times = []
            self.ready_move_start_ns = None
            self.delayed_finished = False
            self.delayed_quiet_feedback = False
            self.stop_reply_ns = None
            self.show_page_deviation = False
            self.observed_asymmetric_progress = False
            self.edge_excursion_m = None
            self.edge_rest_excursion_m = None
            self.edge_rest_target = False
            self.advance()

        def advance(self):
            super().advance()
            if self.start_ns is not None and self.running_motion:
                self.running_motion = len(self.write_calls)
            if self.start_ns is None:
                for side in ('actual', 'target'):
                    self.kin_data[side+'_joint_pose'] = list(self.idle_q)
            if independent and self.ready_move_start_ns is not None and self.running_motion and not self.target_times:
                self.kin_data['actual_joint_pose'][0] = q[0]
                self.observed_asymmetric_progress |= abs(self.kin_data['actual_joint_pose'][1]-q[1])>.01
            if (self.show_page_deviation or (return_to_ready == 'bound_deviation'
                    and self.running_motion and self.ready_move_start_ns is not None)):
                self.kin_data['actual_joint_pose'][3] += .02
            if (return_to_ready == 'bound_post_settle_drift' and self.ready_move_start_ns is not None
                    and self.running_motion == 0 and adapter._web_prepare_authorize is None):
                self.kin_data['actual_joint_pose'][0] = .004
            for side in ('actual', 'target'):
                p, orientation = model.forward(self.kin_data[side+'_joint_pose'])
                self.kin_data[side+'_tcp_pose'] = pose_to_lebai(Pose(p=p, q=orientation))
            if return_to_ready is True and self.ready_move_start_ns is not None:
                elapsed = clock.now_ns()-self.ready_move_start_ns
                acceleration = .096 if 210_000_000 <= elapsed < 320_000_000 else 0.
                self.kin_data['target_joint_acc'] = [acceleration, 0., 0., 0., 0., 0.]
            if (return_to_ready == 'bound_return' and not self.target_times and self.running_motion == 0
                    and self.ready_move_start_ns is not None and control.mode is not TeleopMode.ARMED):
                position = .0015 if clock.now_ns()//20_000_000%2 else .0016
                self.kin_data['actual_joint_pose'][0] = position
                self.kin_data['actual_joint_speed'] = [.0096,0.,0.,0.,0.,0.]
                self.kin_data['actual_joint_acc'] = [.192,0.,0.,0.,0.,0.]
                p, orientation = model.forward(self.kin_data['actual_joint_pose'])
                self.kin_data['actual_tcp_pose'] = pose_to_lebai(Pose(p=p,q=orientation))
            elif return_to_ready == 'bound_return':
                self.kin_data['actual_joint_speed'] = [0.]*6
                self.kin_data['actual_joint_acc'] = [0.]*6

        async def towardj(self, target, acceleration, speed, duration, blend):
            self.target_times.append(clock.now_ns())
            self.target_perf_times.append(perf_counter_ns())
            self.write_calls.append(('towardj', tuple(target), acceleration, speed, duration, blend))
            self.advance()
            self.start = tuple(self.kin_data['actual_joint_pose'])
            self.goal = tuple(target)
            self.start_ns = clock.now_ns()
            return len(self.write_calls)

        async def movej(self, target, acceleration, speed, duration, blend):
            assert return_to_ready and tuple(target) == q
            assert (acceleration, speed, duration, blend) == (.2, .05, 0., 0.)
            assert control.mode is TeleopMode.READY and control.finite_position_session is None
            with pytest.raises(RuntimeError, match='prepare_requires_unlock'):
                await control.prepare()
            await super().movej(target, acceleration, speed, duration, blend)
            self.ready_move_start_ns = clock.now_ns()
            if return_to_ready == 'field_return_receipt':
                clock.advance_ms(115.)
            if return_to_ready == 'late_receipt':
                try:
                    await allow_late_receipt.wait()
                except asyncio.CancelledError:
                    await allow_late_receipt.wait()
            return 0 if return_to_ready == 'unknown_receipt' else len(self.write_calls)

        async def get_velocity_factor(self):
            if return_to_ready in ('watchdog_revoked_before_entry','prepare_revoked_before_entry','field_return_before'):
                factor_read_started.set()
                await release_factor_read.wait()
            return 100

        async def get_motion_state(self, motion_id):
            if replay and self.running_motion and self.robot_state == 'MOVING':
                running_status_entered.set()
                await asyncio.sleep(.211)
            if (return_to_ready is True and not self.delayed_finished
                    and self.ready_move_start_ns is not None
                    and clock.now_ns()-self.ready_move_start_ns >= 500_000_000):
                self.delayed_finished = True
                clock.advance_ms(160)
                heartbeat()
            return await super().get_motion_state(motion_id)

        async def get_kin_data(self):
            if (return_to_ready == 'bound_return' and not self.delayed_quiet_feedback
                    and self.ready_move_start_ns is not None
                    and clock.now_ns()-self.ready_move_start_ns >= 200_000_000):
                self.delayed_quiet_feedback = True
                clock.advance_ms(100)
                heartbeat()
            feedback = await super().get_kin_data()
            excursion = self.edge_excursion_m if self.running_motion else self.edge_rest_excursion_m
            if excursion is not None:
                actual = feedback['actual_tcp_pose']
                upper = settings.startup_tcp_max_m[2]
                feedback['actual_tcp_pose'] = dict(actual, z=upper+excursion)
                if self.running_motion:
                    feedback['target_tcp_pose'] = dict(feedback['target_tcp_pose'], z=upper+.00722)
                    if gap == 'edge_combined_rate':
                        feedback['actual_joint_speed'] = [10.,0.,0.,0.,0.,0.]
                elif gap in ('edge_braking_hard','edge_braking_page'):
                    self.edge_rest_excursion_m = None
            if self.edge_rest_target:
                feedback['target_tcp_pose'] = dict(feedback['target_tcp_pose'],
                    z=settings.startup_tcp_max_m[2]+.00722)
            if (late_stop_settle and self.stop_reply_ns is not None
                    and clock.now_ns()-self.stop_reply_ns >= 217_000_000):
                tcp = feedback['actual_tcp_pose']
                feedback['actual_tcp_pose'] = dict(tcp, x=tcp['x']+.000542)
            return feedback

        async def stop_move(self):
            if gap in ('unknown_stop', 'edge_unknown'):
                raise RuntimeError('no stop receipt')
            if gap == 'short':
                pause_stop_entered.set()
                await release_pause_stop.wait()
            retained_motion = self.running_motion
            await super().stop_move()
            if replay:
                # The log records a returned stop and a final retained task.
                clock.advance_ms(454.)
                self.running_motion = retained_motion
            if self.edge_excursion_m is not None:
                if gap in ('edge_rest_outside', 'edge_rest_hard', 'edge_braking_hard','edge_braking_page'):
                    self.edge_rest_excursion_m = .0018317 if gap == 'edge_rest_outside' else .005
                self.edge_rest_target = gap == 'edge_rest_target'
                self.edge_excursion_m = None
            if late_stop_settle:
                clock.advance_ms(429)
                self.stop_reply_ns = clock.now_ns()

    client = Sdk()
    return_poll_started = asyncio.Event()
    release_return_poll = asyncio.Event()
    preparation_task = None
    if return_to_ready == 'current_start_changed':
        from app.control import real_arm_sweep

        certify = real_arm_sweep.bind_ready_return_path

        def shift_after_certifying(*args, **kwargs):
            path = certify(*args, **kwargs)
            client.idle_q = (start_q[0]+.008, *start_q[1:])
            return path

        monkeypatch.setattr(real_arm_sweep, 'bind_ready_return_path', shift_after_certifying)
    pause_stop_entered = asyncio.Event()
    release_pause_stop = asyncio.Event()
    allow_late_receipt = asyncio.Event()
    factor_read_started = asyncio.Event()
    release_factor_read = asyncio.Event()
    approved_start = (.009,*q[1:]) if return_to_ready == 'start_changed' else start_q
    if return_to_ready == 'bound_start_changed':
        approved_start = (.083,*q[1:])
    route = bind_ready_return_path(settings,model,approved_start,independent_progress=independent) if bound_return else None
    window = WebWindow(lambda:sleep(.011) if changing else None, arm_sweep=True, continuous_sweep=True,
                      prepare_return_path=route,
                      operator_confirmed_return=operator_return, grasp_controls=operator_return or gap_replay,
                      **({'prepare_current_target': q} if from_current or operator_return else
                         {'prepare_return': (approved_start, q)} if return_to_ready else {}))
    if operator_stop:
        from scripts.run_finite_position_web import STOP_LIMIT
        # Simulate an ongoing session that has used all legacy stop slots.
        window.entries['stop_move'] = STOP_LIMIT

    async def factory(ip):
        assert ip == settings.ip
        return WindowClient(client, window)
    diagnostics = []
    revocations = []

    class Recorder(NoopRecorder):
        def try_write_event(self, event, _clock_ns):
            if event['kind'] == 'sweep_prepare_revoked':
                revocations.append(event)
            return True

    async def record(event, _clock_ns):
        if event["kind"] == "real_sweep_towardj_target":
            diagnostics.append(event)

    async def sleep_with_frames(seconds):
        await clock.sleep(seconds)
        if return_to_ready is True or bound_return or from_current or operator_return:
            heartbeat()
        if asyncio.current_task() is preparation_task and not return_poll_started.is_set():
            assert client.running_motion
            return_poll_started.set()
            await release_return_poll.wait()
        if return_to_ready == 'bound_page_deviation' and client.running_motion:
            client.show_page_deviation = True
            try:
                await adapter.get_state()
            finally:
                client.show_page_deviation = False

    adapter = RealFinitePositionAdapter(settings, client_factory=factory, position_model=model,
        authorize=window.check, allow_vr=True, arm_sweep=True, continuous_sweep=True,
        clock=clock.now_ns, sleep=sleep_with_frames, event_callback=record, grasp_controls=operator_return or gap_replay)
    adapter.ar60_enabled = operator_return or gap_replay
    control = RobotControl(backend=adapter, latest=LatestVRFrame(), clock=clock, recorder=Recorder(),
        prepare_on_arm=True, explicit_preparation=True)
    original_prepare = adapter.prepare
    phases = []
    prepare_sample_times = []
    quiet_feedback_windows = []
    original_progress = adapter._check_sweep_return_progress

    def record_progress(snapshot, motion_id):
        prepare_sample_times.append(snapshot.captured_ns)
        original_progress(snapshot, motion_id)
        if snapshot.robot_state.value == 'IDLE' and adapter._sweep_return_settled_feedback(snapshot):
            quiet_feedback_windows.append((snapshot.captured_ns, snapshot.read_completed_ns))

    adapter._check_sweep_return_progress = record_progress

    async def track_prepare(options, on_phase, **kwargs):
        def record_phase(phase):
            phases.append(phase)
            on_phase(phase)
        await original_prepare(options, record_phase, **kwargs)
        if return_to_ready == 'field_return_handoff':
            clock.advance_ms(117.)
            asyncio.get_running_loop().call_later(.015, heartbeat)

    adapter.prepare = track_prepare
    frame_seq = seq = 0

    def heartbeat():
        nonlocal frame_seq
        frame_seq += 1
        control.latest.publish(VRFrame(v=1, type='vr_frame', session_id='quest-test',
            seq=frame_seq, client_mono_ms=frame_seq, tracking_valid=True, visibility='visible',
            right=dict(p=[0,0,0], q=[0,0,0,1], grip=False, trigger=0)), clock.now_ns())

    def offer(sweep=None):
        nonlocal seq
        seq += 1
        heartbeat()
        message = dict(v=1, type='finite_position_input', session_id='xr-finite-test',
            generation=control.control_generation, seq=seq, vector=[0,0,0],
            kind='release' if sweep is None else 'held')
        if sweep is not None:
            message['relative_sweep'] = sweep
        control.accept_position_input(_parse_message(message), clock.now_ns())

    observer = None

    async def poll_display():
        while True:
            await control.state_message()
            await asyncio.sleep(.02)

    try:
        await adapter.connect()
        control.machine.mode = TeleopMode.READY
        heartbeat()
        await control.tick()
        await control.arm()
        assert not client.write_calls
        if return_to_ready in ('current_return', 'current_start_changed'):
            client.idle_q = start_q
        elif return_to_ready == 'current_ready':
            client.idle_q = q
        heartbeat()
        if return_to_ready in ('watchdog_revoked_before_entry','prepare_revoked_before_entry','field_return_before'):
            async with asyncio.timeout(1.):
                pending = asyncio.create_task(control.prepare())
                await factor_read_started.wait()
                clock.advance_ms(field_gap_ms or 260.)
                if return_to_ready == 'watchdog_revoked_before_entry':
                    await control.tick()
                release_factor_read.set()
                with pytest.raises(RuntimeError,match='arm_prepare'):
                    await pending
                await control.tick()
            assert not client.write_calls and control.mode is TeleopMode.DISARMED
            return
        if return_to_ready in ('start_changed','tracking_lost','unknown_receipt','late_receipt','field_return_receipt',
                               'bound_start_changed','bound_deviation','bound_page_deviation','bound_post_settle_drift'):
            with pytest.raises(RuntimeError,match='arm_prepare_failed'):
                await control.prepare()
            assert control.mode is not TeleopMode.ARMED and control.finite_position_session is None
            assert window.native_entries['towardj']==0
            if return_to_ready in ('start_changed','bound_start_changed'):
                assert not client.write_calls and window.native_entries['stop_move']==0
            else:
                assert window.native_entries['movej']==1 and window.native_entries['stop_move']==1
            if return_to_ready in ('unknown_receipt','late_receipt'):
                assert adapter._latched_fault=='stop_unverified'
                assert 'movej' in adapter._motion_calls.unknown_methods
                allow_late_receipt.set()
                await asyncio.sleep(0)
                assert 'movej' in adapter._motion_calls.unknown_methods
            return
        if return_to_ready in ('current_outside', 'current_start_changed'):
            reason = 'ready_return' if return_to_ready == 'current_outside' else 'return_start_changed'
            with pytest.raises(RuntimeError, match=f'arm_prepare_failed:{reason}'):
                await control.prepare()
            assert not client.write_calls and control.mode is not TeleopMode.ARMED
            return
        if operator_return:
            assert adapter._tcp_inside_startup_envelope(adapter._snapshot.actual_tcp) == (
                return_to_ready == 'operator_ready')
        if operator_stop:
            async with asyncio.timeout(2.):
                preparation_task = asyncio.create_task(control.prepare())
                try:
                    if replay:
                        watched = {asyncio.create_task(event.wait())
                                   for event in (return_poll_started, running_status_entered)}
                        try:
                            await asyncio.wait(watched, return_when=asyncio.FIRST_COMPLETED)
                            clock.advance_ms(201.)
                            await control.tick()
                        finally:
                            for task in watched:
                                task.cancel()
                            await asyncio.gather(*watched, return_exceptions=True)
                    else:
                        await return_poll_started.wait()
                        if field_gap_ms is not None:
                            if return_to_ready != 'field_return_handoff':
                                clock.advance_ms(field_gap_ms)
                            if return_to_ready == 'field_return_blind':
                                heartbeat()  # a late frame cannot hide a full outage
                            if return_to_ready == 'field_return_lost':
                                previous = control.latest.snapshot().frame
                                frame_seq += 1
                                control.latest.publish(previous.model_copy(update={
                                    'seq':frame_seq, 'tracking_valid':False}), clock.now_ns())
                                heartbeat()  # transient loss also revokes the return
                            if return_to_ready == 'field_return_B':
                                await control.disarm()
                            elif return_to_ready not in ('field_return_poll','field_return_poll_timeout'):
                                await control.tick()
                            if return_to_ready == 'field_return_199':
                                heartbeat()  # deliver at 199 ms, before the next 20 ms poll
                        else:
                            await control.disarm()
                finally:
                    release_return_poll.set()
                    if can_bridge:
                        await preparation_task
                    else:
                        with pytest.raises(RuntimeError, match='arm_prepare'):
                            await preparation_task
            if can_bridge:
                assert control.mode is TeleopMode.ARMED
                assert not revocations and not control._fault and not adapter._latched_fault
                assert [c[0] for c in client.write_calls] == ['movej']
                assert control.finite_position_session.phase == 'ready'
                assert clock.now_ns()-control.latest.snapshot().received_ns < 100_000_000
                return
            assert control.mode is TeleopMode.DISARMED
            assert control.finite_position_session is None
            assert adapter._latched_fault is None
            assert [call[0] for call in client.write_calls] == ['movej', 'stop_move']
            if replay:
                assert not running_status_entered.is_set()
                transaction = adapter._stop_transaction
                assert transaction.confirmed
                assert transaction.stable_anchor.raw_running_motion == 1
                assert transaction.stable_anchor.motion_state == 'FINISHED'
                assert not adapter._snapshot_calls.unknown_methods
                assert revocations[-1]['source'] == 'preparation_guard_observed'
                assert not revocations[-1]['generation_changed']
                assert revocations[-1]['frame_age_ms'] >= 100.
                return
            if field_gap_ms is not None:
                expected = {'field_return_poll_timeout':'preparation_authority_check',
                            'field_return_B':'disarm_request'}.get(return_to_ready,'preparation_guard_observed')
                assert revocations[0]['source'] == expected
                if return_to_ready not in ('field_return_lost','field_return_blind'):
                    assert revocations[0]['frame_age_ms'] == pytest.approx(field_gap_ms, abs=.001)
                assert adapter._stop_transaction.confirmed
            else:
                assert revocations[-1]['source'] == 'disarm_request'
            if late_stop_settle:
                assert clock.now_ns()-client.stop_reply_ns>500_000_000
                client.stop_reply_ns = None
            for _ in range(3):
                heartbeat()
                await control.tick()
            with pytest.raises(RuntimeError, match='prepare_requires_unlock'):
                await control.prepare()
            assert window.native_entries['movej'] == window.native_entries['stop_move'] == 1
            assert window.native_entries['towardj'] == 0
            # An explicit new A/A can prepare again after a verified stop.
            heartbeat()
            await control.arm()
            assert window.native_entries['movej'] == 1
            await control.prepare()
            assert window.native_entries['movej'] == 2
            assert control.finite_position_session.lead_profile == 'ar60-spatial-smooth-v1'
            assert control.mode is TeleopMode.ARMED
            return
        preparing_since = clock.now_ns()
        await control.prepare()
        session = control.finite_position_session
        assert type(session).follow is GraspTrackingSession.follow
        if operator_return:
            assert session.lead_profile == "ar60-spatial-smooth-v1"
            assert control.mode is TeleopMode.ARMED
            assert [call[0] for call in client.write_calls] == (
                [] if return_to_ready == 'operator_ready' else ['movej'])
            if return_to_ready == 'operator_outside':
                assert quiet_feedback_windows[-1][0]-quiet_feedback_windows[0][1] >= 300_000_000
            else:
                assert clock.now_ns()-preparing_since >= 300_000_000
                assert phases == ['stabilizing']
            return
        assert control._position_status_message().continuous_sweep
        if return_to_ready in ('bound_ready_before_return', 'current_ready'):
            assert control.mode is TeleopMode.ARMED and not client.write_calls
            return
        assert [call[0] for call in client.write_calls] == (['movej'] if return_to_ready else [])
        if return_to_ready is True:
            assert client.delayed_finished
            assert prepare_sample_times[-1]-client.ready_move_start_ns >= 620_000_000
            assert phases == ['homing', 'stabilizing']
        if return_to_ready == 'bound_return':
            assert client.delayed_quiet_feedback
            assert quiet_feedback_windows[-1][0]-quiet_feedback_windows[0][1] >= 300_000_000
        if independent:
            assert client.observed_asymmetric_progress and window.native_entries['stop_move']==0
        if return_to_ready in ('bound_rearm','bound_rearm_away'):
            client.idle_q=q
            await control.disarm()
            if return_to_ready=='bound_rearm_away':
                client.idle_q=start_q
            heartbeat()
            await control.tick()
            await control.arm()
            before=list(client.write_calls)
            if return_to_ready=='bound_rearm':
                await control.prepare()
                assert control.mode is TeleopMode.ARMED and control.finite_position_session is not session
                session=control.finite_position_session
            else:
                with pytest.raises(RuntimeError,match='return_already_used'):
                    await control.prepare()
                assert control.mode is not TeleopMode.ARMED and control.finite_position_session is None
            assert client.write_calls==before and window.native_entries['movej']==1
            if return_to_ready=='bound_rearm_away':
                return
        if changing:
            assert (session.sweep_acceleration, session.sweep_joint_speed) == (5., 1.5)
            observer = asyncio.create_task(poll_display())
        else:
            session.configure_sweep(.2, 1., .05)
            with pytest.raises(ValueError, match='outside_site_limits'):
                session.configure_sweep(5., 1., 1.5)

        if gap == 'short':
            offer((0.,0.,0.))
            await control.tick()
            clock.advance_ms(141)
            async with asyncio.timeout(1):
                while session.busy:
                    await asyncio.sleep(.005)
            assert session.phase == 'hold' and not client.write_calls
            offer()
        offer((0.,0.,0.))
        await control.tick()
        previous = (0.,0.,0.)
        for stage in ((.006,0.,.004), (.011,.001,.008), (.019,.003,.010), (.007,0.,.004)):
            for sample in range(1,14):
                offer(tuple(a+(b-a)*sample/13 for a,b in zip(previous,stage,strict=True))
                    if changing else stage)
                await asyncio.sleep(.016)
                clock.advance_ms(16)
            previous = stage
        assert window.native_entries['towardj'] >= 3
        await asyncio.sleep(0)
        writes = [call for call in client.write_calls if call[0] == 'towardj']
        assert len(diagnostics) == len(writes)
        for event, write, native_ns in zip(diagnostics, writes, client.target_perf_times, strict=True):
            assert tuple(event['requested_joint_target_rad']) == write[1]
            timing = event['diagnostic_timing']
            assert timing['clock'] == 'time.perf_counter_ns'
            assert timing['sdk_await_started_ns'] <= native_ns <= timing['sdk_await_completed_ns']
        if gap and gap.startswith('edge_'):
            generation = control.control_generation
            assert client.running_motion and client.running_motion in session.owned
            count = window.native_entries['towardj']
            if gap=='edge_braking_page':
                read=adapter._read_snapshot
                async def first_page_read(**kw):
                    if kw.get('read_purpose')=='stop_verification' and client.edge_rest_excursion_m:
                        # The first page read consumes the one-shot 5 mm excursion.
                        # A concurrent observer can get it before this hook acquires
                        # the SDK lock. Check the retained maximum, not which reader won.
                        await read(read_purpose='state')
                        await read(read_purpose='state')
                        assert adapter._sweep_page_excursion_m == pytest.approx(.005)
                    return await read(**kw)
                adapter._read_snapshot=first_page_read
            client.edge_excursion_m = .005 if gap == 'edge_fault' else .0018317
            async with asyncio.timeout(2):
                while session.busy:
                    heartbeat()
                    await asyncio.sleep(.01)
            await control.tick()
            assert window.native_entries['stop_move'] == 1
            assert window.native_entries['towardj'] == count
            if gap in ('edge_fault', 'edge_rest_hard', 'edge_braking_hard','edge_braking_page'):
                assert control._fault == 'position_tcp_outside_startup_envelope'
                if gap == 'edge_braking_page':
                    assert adapter.sweep_stop_box_excursion_m == pytest.approx(.005)
                return
            if gap == 'edge_combined_rate':
                assert control._fault == 'position_reported_rate_limit'
                return
            if gap == 'edge_unknown':
                assert control._fault == 'stop_unverified'
                assert control.finite_position_session is session
                return
            if gap in ('edge_rest_outside', 'edge_rest_target'):
                assert control.mode is TeleopMode.DISARMED
                assert control._fault is None
                assert control.finite_position_session is None
                with pytest.raises(ValueError, match='position_not_prepared'):
                    offer((0.,0.,0.))
                return
            replacement = control.finite_position_session
            assert control._fault is None
            assert replacement is not session
            assert control.control_generation != generation
            assert replacement.phase == 'hold'
            assert replacement.reason == 'grasp_workspace_limit'
            with pytest.raises(ValueError, match='requires_release'):
                offer((0.,0.,0.))
            offer()
            offer((0.,0.,0.))
            await control.tick()
            for i in range(16):
                offer((-i*.0005,0.,-i*.00015))
                await asyncio.sleep(.016)
                clock.advance_ms(16)
            assert window.native_entries['towardj'] > count
            assert all(session.workspaces['side'].contains_feedback(model.forward(call[1])[0])
                       for call in client.write_calls if call[0]=='towardj')
            offer()
            async with asyncio.timeout(2):
                while replacement.busy:
                    heartbeat()
                    await asyncio.sleep(.016)
                    clock.advance_ms(16)
            assert replacement.phase == 'ready', replacement.reason
            return
        if gap:
            generation = control.control_generation
            last_input = session.gate.latest.received_ns
            gap_ms = 109 if gap == 'short' else 141
            clock.advance_ms(gap_ms - (clock.now_ns() - last_input)/1_000_000)
            deadline = asyncio.get_running_loop().time() + 1.
            while session.busy and asyncio.get_running_loop().time() < deadline:
                await asyncio.sleep(.005)
            count = window.native_entries['towardj']
            assert client.target_times[-1] - last_input < 100_000_000
            if gap_replay:
                # Feed the recorded stop sample only after the real stop verification path.
                original_stop = control._stop_backend
                async def confirmed_frame(reason):
                    ok = await original_stop(reason)
                    assert ok and adapter._stop_transaction.confirmed
                    speed = .021 if gap == 'field_stop_moving' else -.009587379924285258
                    adapter._snapshot = replace(adapter._snapshot,
                        actual_qd=(0.,speed,0.,0.,0.,0.),
                        target_qd=((0.,.021,0.,0.,0.,0.) if gap == 'field_stop_target' else (0.,)*6),
                        motion_state="FINISHED", running_motion=None,
                        captured_ns=clock.now_ns()-(101_000_000 if gap == 'field_stop_stale' else 8_000_000))
                    if gap == 'field_stop_binding':
                        def unavailable(*args):
                            raise ValueError('position_binding_unavailable')
                        monkeypatch.setattr(adapter,'bind_position_generation',unavailable)
                    return ok
                control._stop_backend = confirmed_frame
            if gap == 'short':
                recovering = asyncio.create_task(control.tick())
                try:
                    await asyncio.wait_for(pause_stop_entered.wait(), .5)
                    wire_status = control._position_status_message()
                    assert wire_status.generation == control.control_generation
                    assert wire_status.generation != generation
                    assert wire_status.phase == 'hold' and wire_status.reason == 'position_input_expired'
                    heartbeat()
                    with pytest.raises(ValueError):
                        offer((0.,0.,0.))
                    assert window.native_entries['towardj'] == count
                finally:
                    release_pause_stop.set()
                    await recovering
            else:
                await control.tick()
            if gap_replay:
                control._stop_backend = original_stop
                assert window.native_entries['towardj'] == count
                if gap == 'field_stop_binding':
                    assert control._fault == 'position_binding_unavailable'
                    return
                if gap == 'field_stop_stale':
                    assert control._fault is None and control.mode == TeleopMode.DISARMED
                    assert control.finite_position_session is None
                    return
                if gap in ('field_stop_moving','field_stop_target'):
                    assert control._fault == 'grasp_recovery_motion_unverified'
                    assert control.finite_position_session is None
                    return
            if gap == 'unknown_stop':
                assert control._fault == 'stop_unverified'
                assert control.finite_position_session is session
                with pytest.raises(ValueError):
                    offer((0.,0.,0.))
                assert window.native_entries['towardj'] == count
                return
            assert control._fault is None
            replacement = control.finite_position_session
            assert replacement is not session
            assert replacement.phase == 'hold' and replacement.reason == 'position_input_expired'
            assert control.control_generation != generation
            assert window.native_entries['stop_move'] == 1
            assert window.native_entries['towardj'] == count
            with pytest.raises(ValueError, match='requires_release'):
                offer((0.,0.,0.))
            with pytest.raises(ValueError, match='position_input_rejected'):
                control.accept_position_input(_parse_message(dict(v=1, type='finite_position_input',
                    session_id='xr-finite-test', generation=generation, seq=seq+1,
                    vector=[0,0,0], kind='release')), clock.now_ns())
            received = control.latest.snapshot()
            replacement.heartbeat = lambda: replace(received, received_ns=clock.now_ns(),
                frame=received.frame.model_copy(update={'session_id':'quest-other'}))
            try:
                with pytest.raises(ValueError, match='position_headset_input_unavailable'):
                    offer()
            finally:
                replacement.heartbeat = control.latest.snapshot
            offer()
            with pytest.raises(ValueError, match='requires_zero'):
                offer((.004,0.,0.))
            offer((0.,0.,0.))
            await control.tick()
            for _ in range(13):
                offer((.005,0.,.003))
                await asyncio.sleep(.016)
                clock.advance_ms(16)
            assert window.native_entries['towardj'] > count
            await asyncio.sleep(0)
            assert {event['generation'] for event in diagnostics[count:]}=={control.control_generation}
            session = replacement
            if gap == 'field_stop_repeat':
                # A fresh heartbeat can coexist with stale intent. Exercise both that
                # case and a missing headset frame without recreating the owner.
                for index, delay_ms in enumerate((164, 112)):
                    generation = control.control_generation
                    last = session.gate.latest.received_ns
                    clock.advance_ms(delay_ms - (clock.now_ns() - last)/1e6)
                    if index == 0:
                        heartbeat()
                    async with asyncio.timeout(1):
                        while session.busy:
                            await asyncio.sleep(.005)
                    count = window.native_entries['towardj']
                    control._stop_backend = confirmed_frame
                    try:
                        await control.tick()
                    finally:
                        control._stop_backend = original_stop
                    assert control._fault is None
                    assert window.native_entries['stop_move'] == index + 2
                    assert control.control_generation != generation
                    session = control.finite_position_session
                    assert session.phase == 'hold' and session.reason == 'position_input_expired'
                    with pytest.raises(ValueError, match='requires_release'):
                        offer((0.,0.,0.))
                    assert window.native_entries['towardj'] == count
                    offer()
                    offer((0.,0.,0.))
                    await control.tick()
                    sign = -1 if index == 0 else 1
                    for _ in range(13):
                        offer((sign*.005,0.,sign*.003))
                        await asyncio.sleep(.016)
                        clock.advance_ms(16)
                    assert window.native_entries['towardj'] > count
                    assert {d['generation'] for d in diagnostics[count:]} == {control.control_generation}
        offer()
        count = window.native_entries['towardj']
        async with asyncio.timeout(2):
            while session.busy:
                heartbeat()
                await asyncio.sleep(.016)
                clock.advance_ms(16)
        assert session.phase == 'ready', session.reason
        assert window.native_entries['towardj'] == count
        assert {call[0] for call in client.write_calls} == (
            {'towardj'} | ({'stop_move'} if gap or return_to_ready=='bound_rearm' else set())
            | ({'movej'} if return_to_ready else set()))
        for call in client.write_calls:
            if call[0] == 'towardj':
                assert session.workspaces['side'].contains_feedback(model.forward(call[1])[0])
    finally:
        release_pause_stop.set()
        allow_late_receipt.set()
        if observer is not None:
            observer.cancel()
            try:
                await observer
            except asyncio.CancelledError:
                pass
        if adapter._client is not None:
            try:
                await adapter.disconnect()
            except BackendCommandError as error:
                assert ((gap in ('unknown_stop','edge_unknown') and str(error) == 'sdk_call_failed:stop_move')
                        or (return_to_ready in ('unknown_receipt','late_receipt') and str(error) == 'stop_unverified'))
                assert adapter._client is None


@pytest.mark.parametrize('pose_matches', [True, False])
async def test_confirm_saved_pose_changes_only_control_state(pose_matches):
    from dataclasses import replace
    from tests.robots.test_finite_position_web import profile
    from app.robots.finite_position_web import RealFinitePositionAdapter

    settings, client, clock = profile()
    observed = tuple(client.kin_data['actual_joint_pose'])
    ready = observed if pose_matches else (observed[0]+.006, *observed[1:])
    settings = replace(settings, teleop_ready_q=ready)

    async def factory(ip):
        assert ip==settings.ip
        return client

    adapter=RealFinitePositionAdapter(settings,client_factory=factory,position_model=client.model,
        authorize=lambda:None,allow_vr=True,arm_sweep=True,clock=clock.now_ns,sleep=clock.sleep)
    latest=LatestVRFrame()
    control=RobotControl(backend=adapter,latest=latest,clock=clock,recorder=NoopRecorder(),
        prepare_on_arm=True,explicit_preparation=True)
    await adapter.connect()
    control.machine.mode=TeleopMode.READY
    latest.publish(VRFrame(v=1,type='vr_frame',session_id='quest-test',seq=1,client_mono_ms=1,
        tracking_valid=True,visibility='visible',right=dict(p=[0,0,0],q=[0,0,0,1],grip=False,trigger=0)),clock.now_ns())
    try:
        await control.tick()
        await control.arm()
        assert client.write_calls==[]
        if pose_matches:
            await control.prepare()
            assert control.machine.mode==TeleopMode.ARMED and control.finite_position_session is not None
            assert adapter._position_estimated_duration_s==3.5
        else:
            with pytest.raises(RuntimeError,match='arm_prepare_failed'):
                await control.prepare()
            assert control.finite_position_session is None
        assert client.write_calls==[]
    finally:
        await adapter.disconnect()


def goal(*, ready_yaw=0., half_width=.03):
    center = tuple(Rotation.from_euler('z', ready_yaw).apply((-.36, -.08, .22)))
    return ArmSweepGoal(center, (0., 0., 0., 1.), ready_yaw,
        tuple(p-half_width for p in center), tuple(p+half_width for p in center))


def test_rotate_about_joint_one_and_keep_tool_relative_to_arm():
    sweep = goal(ready_yaw=.41)
    sweep.offer((.02, 0., 0.))
    p, q = sweep.step(sweep.origin, .002)
    turn = Rotation.from_quat(q).as_rotvec()[2]
    assert turn > 0
    assert p == pytest.approx(Rotation.from_euler('z', turn).apply(sweep.origin))
    assert math.dist(p, sweep.origin) <= .002


def test_mixed_sweep_and_lift_and_extension_keep_all_axes():
    sweep = goal(ready_yaw=-.38)
    sweep.offer((.01, .008, .008))
    p, q = sweep.step(sweep.origin, .002)
    assert Rotation.from_quat(q).as_rotvec()[2] > 0
    assert p[2] > sweep.origin[2]
    assert math.hypot(*p[:2]) > math.hypot(*sweep.origin[:2])


def test_nonzero_tool_geometry_matches_joint_one_reference():
    from app.commissioning.finite_position_site import MdhPositionModel
    from tests.robots.real_settings import control_settings

    settings = control_settings()
    model = MdhPositionModel.from_settings(settings)
    q0 = (.31, -1., 1., -.2, 1.57, .4)
    origin, orientation = model.forward(q0)
    sweep = ArmSweepGoal(origin, orientation, q0[0],
        tuple(x-.03 for x in origin), tuple(x+.03 for x in origin))
    sweep.offer((.02, 0., 0.))
    point, orientation_goal = sweep.step(origin, .002)
    from app.robots.finite_position_plan import angle

    turn = (Rotation.from_quat(orientation_goal)*Rotation.from_quat(orientation).inv()).as_rotvec()[2]
    p_fk, q_fk = model.forward((q0[0]+turn, *q0[1:]))
    assert point == pytest.approx(p_fk, abs=1e-9)
    assert angle(orientation_goal, q_fk) < 1e-9


def test_at_side_boundary_vertical_input_and_immediate_retreat():
    sweep = goal(half_width=.015)
    sweep.offer((.20, 0., .005))
    at_edge = sweep.position
    assert at_edge[2] == pytest.approx(sweep.origin[2]+.005)
    sweep.offer((.45, 0., .010))
    assert sweep.position[:2] == pytest.approx(at_edge[:2])
    assert sweep.position[2] > at_edge[2]
    sweep.offer((.44, 0., .010))
    assert math.dist(sweep.position[:2], at_edge[:2]) > .001


def test_no_step_with_neutral_or_subresolution_input():
    sweep = goal()
    with pytest.raises(ValueError, match='position_sweep_deadband'):
        sweep.step(sweep.origin, .002)
    sweep.offer((0., 0., .0005))
    with pytest.raises(ValueError, match='position_sweep_deadband'):
        sweep.step(sweep.origin, .002)


@pytest.mark.parametrize('case', ['normal', 'held_one_step', 'regrip_after_hold', 'release_before_write', 'reverse_before_write',
    'stale_headset_before_write', 'foreign_headset_before_write',
    'disconnect_before_write', 'disconnect_after_write', 'late_reply',
    'input_gap_before_entry', 'input_gap_in_read', 'unknown_read_after_gap', 'input_gap_in_motion',
    'late_held_then_release', 'prior_plan_fault'])
async def test_real_sweep_wire_to_finite_adapter(monkeypatch, case):
    adapter, client, clock = await make(allow_vr=True, arm_sweep=True)
    await adapter.connect()
    control = RobotControl(backend=adapter, latest=LatestVRFrame(), clock=clock, recorder=NoopRecorder())
    control.machine.mode = TeleopMode.ARMED
    control._install_position_session()
    assert control._position_status_message().arm_sweep
    session = control.finite_position_session
    seq = 0
    guarded_entries = 0
    frame_seq = 0

    def heartbeat(session_id='quest-test'):
        nonlocal frame_seq
        frame_seq += 1
        control.latest.publish(VRFrame(v=1, type='vr_frame', session_id=session_id,
            seq=frame_seq, client_mono_ms=frame_seq, tracking_valid=True, visibility='visible',
            right=dict(p=[0, 0, 0], q=[0, 0, 0, 1], grip=False, trigger=0)), clock.now_ns())

    original_state = client.get_robot_state
    original_ik = client.kinematics_inverse

    async def delayed_ik(*args):
        if case in ('input_gap_in_read', 'unknown_read_after_gap'):
            await clock.sleep(.101)
            heartbeat()
            await session.advance()
            if case == 'unknown_read_after_gap':
                await asyncio.sleep(.25)
        if case == 'prior_plan_fault':
            return list(client.kin_data['actual_joint_pose'])
        return await original_ik(*args)

    monkeypatch.setattr(client, 'kinematics_inverse', delayed_ik)

    async def live_state():
        heartbeat()
        if case=='held_one_step' and guarded_entries and not session.gate.released:
            offer((0.,0.,.01))
        return await original_state()

    monkeypatch.setattr(client, 'get_robot_state', live_state)

    def offer(sweep=None):
        nonlocal seq
        heartbeat()
        seq += 1
        row = dict(v=1, type='finite_position_input', session_id='xr-finite-test',
            generation=control.control_generation, seq=seq, vector=[0, 0, 0],
            kind='release' if sweep is None else 'held')
        if sweep is not None:
            row['relative_sweep'] = sweep
        control.accept_position_input(_parse_message(row), clock.now_ns())

    async def guarded(args, check):
        nonlocal guarded_entries
        guarded_entries += 1
        if case == 'release_before_write':
            offer()
        elif case == 'reverse_before_write':
            offer((0., 0., -.012))
        elif case == 'disconnect_before_write':
            control._disconnecting = True
        elif case == 'stale_headset_before_write':
            await clock.sleep(.101)
        elif case == 'foreign_headset_before_write':
            heartbeat('quest-other')
        check()
        result = await client.movej(*args)
        if case == 'late_reply':
            await asyncio.sleep(.25)
        elif case == 'disconnect_after_write':
            control._disconnecting = True
        elif case == 'input_gap_in_motion':
            await clock.sleep(.101)
            heartbeat()
        elif case == 'late_held_then_release':
            await clock.sleep(.101)
            with pytest.raises(ValueError, match='position_input_expired'):
                offer((0., 0., .015))
            with pytest.raises(ValueError, match='position_input_expired'):
                offer()
        elif case != 'held_one_step':
            offer()
        return result

    monkeypatch.setattr(client, '_position_guarded_movej', guarded, raising=False)
    try:
        with pytest.raises(ValueError, match='neutral_grip'):
            offer((0., 0., .01))
        offer((0., 0., 0.))
        await session.advance()
        assert session.worker is None and not client.write_calls
        if case == 'regrip_after_hold':
            session.phase = 'hold'
            offer()
            offer((0., 0., 0.))
        offer((0., 0., .01))
        if case == 'normal':
            await session.advance()
            assert session.worker is None
        offer((0., 0., .01))
        if case == 'input_gap_before_entry':
            await clock.sleep(.101)
            heartbeat()
        await session.advance()
        if session.worker is not None:
            await session.worker
        if case == 'unknown_read_after_gap':
            assert session.phase == 'fault'
            assert adapter._snapshot_calls.unknown_methods == {'kinematics_inverse'}
            assert not client.write_calls
            return
        if case == 'prior_plan_fault':
            assert session.phase == 'fault' and session.reason == 'position_ik_endpoint_mismatch'
            await clock.sleep(.101)
            with pytest.raises(ValueError, match='position_session_closed'):
                offer((0., 0., .02))
            assert session.phase == 'fault' and session.reason == 'position_ik_endpoint_mismatch'
            assert not client.write_calls
            return
        if case in ('input_gap_before_entry', 'input_gap_in_read'):
            await session.advance()
            assert session.phase == 'hold' and session.reason == 'position_input_expired'
            assert not session.closed and not client.write_calls
            assert not adapter._snapshot_calls.unknown_methods
            with pytest.raises(ValueError, match='position_sweep_requires_release'):
                offer((0., 0., 0.))
            offer()
            offer((0., 0., 0.))
            await session.advance()
            assert session.phase == 'ready' and session.worker is None
            return
        assert guarded_entries == 1, session.reason
        if case in ('normal', 'regrip_after_hold'):
            assert session.phase == 'ready', session.reason
            assert [row[0] for row in client.write_calls] == ['movej']
            assert client.kin_data['actual_tcp_pose']['z'] == pytest.approx(.402)
            await session.advance()
            assert adapter._client.move_entries == 1
            offer((0., 0., 0.))
            await session.advance()
            assert session.worker is None  # no jump on regrip
        elif case == 'held_one_step':
            offer((0.,0.,.015))
            await session.advance()
            assert session.worker is None and session.phase=='hold'
            assert adapter._client.move_entries==1
            offer()
            offer((0.,0.,0.))
            await session.advance()
            assert session.worker is None and adapter._client.move_entries==1
        elif case == 'late_reply':
            assert session.phase == 'fault' and adapter._latched_fault == 'stop_unverified'
            assert adapter._client.move_entries == 1
            await session.advance()
            assert adapter._client.move_entries == 1
        elif case == 'disconnect_after_write':
            assert session.phase == 'fault'
            assert [row[0] for row in client.write_calls] == ['movej', 'stop_move']
        elif case in ('input_gap_in_motion', 'late_held_then_release'):
            assert session.phase == 'fault' and session.reason == 'position_input_expired'
            assert [row[0] for row in client.write_calls] == ['movej', 'stop_move']
        else:
            assert not client.write_calls
            assert adapter._client.move_entries == 0
    finally:
        await adapter.disconnect()
