"""Shared fixed-orientation XR follower and the admitted Docker profile."""
import asyncio
from collections import Counter
import math

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from app.commissioning.finite_position_site import MdhPositionModel
from app.control.cartesian_pvat_reference import MdhReferenceModel
from app.control.endpoint_follow import ENDPOINT_REPLY_TIMEOUT_NS, EndpointMailbox
from app.control.finite_position_gate import PositionGate
from app.control.finite_position_types import COARSE_GRASP_ARRIVAL, INPUT_NS, PositionView
from app.control.vr_pose_reference import VRPoseReference
from app.digital_twin.docker_kinematics import nominal_forward_batch
from app.recording.clock_anchor import sample_performance_ns
from app.robots.finite_position_plan import angle
from app.robots.finite_position_acceleration import PositionAccelerationMonitor
from app.robots.lebai_codec import joint_vector, pose_to_lebai
from app.schemas.messages import Pose


SIDE_SPAN_M = .050
SIDE_MARGIN_M = .008
TOP_SPAN_M = .024
TOP_MARGIN_M = .006
LEAD_M = .012
SEND_PERIOD_NS = 100_000_000
SWEEP_PLANNING_RESERVE_NS = 35_000_000
SWEEP_FEEDBACK_WAKE_RESERVE_NS = 5_000_000
SWEEP_MAX_FEEDBACK_LEAD_NS = INPUT_NS-SWEEP_PLANNING_RESERVE_NS-SWEEP_FEEDBACK_WAKE_RESERVE_NS
SWEEP_TARGET_DELTA_M = .0008
SWEEP_FINE_TARGET_DELTA_M = .0004
WRIST_LEAD_RAD = math.radians(2)
GRASP_SETTLING_MAX_AGE_NS = 200_000_000
ARRIVAL_M = .001
ARRIVAL_RAD = math.radians(1)
# Rounded down from the 540 deg/s² configuration shown in the LM3 manual.
SWEEP_MAX_ACCELERATION = 9.42
SWEEP_WEB_ACCELERATIONS = (
    tuple(tick/100 for tick in range(10, 61))
    + tuple(tick/10 for tick in range(7, 95))
    + (SWEEP_MAX_ACCELERATION,)
)
SWEEP_JOINT_SPEEDS = tuple(tick/10 for tick in range(1, 31)) + (3.14,)
SWEEP_MOTION_SCALES = tuple(tick/10 for tick in range(5, 21))


class DockerSweepAccelerationMonitor(PositionAccelerationMonitor):
    maximum_limit = SWEEP_WEB_ACCELERATIONS[-1]


class SideGraspWorkspace:
    def __init__(self, center, *, lower_offset=(-SIDE_SPAN_M,)*3, upper_offset=(SIDE_SPAN_M,)*3):
        self.lower = tuple(x+offset for x,offset in zip(center,lower_offset))
        self.upper = tuple(x+offset for x,offset in zip(center,upper_offset))

    def project(self, point):
        return tuple(np.clip(point, self.lower, self.upper))

    def advance(self, goal, previous_hand, hand):
        delta = VRPoseReference.axes.apply(np.subtract(hand, previous_hand))
        return self.project(np.add(goal, delta))

    def clearance(self, point):
        return min(min(x-lo, hi-x) for x, lo, hi in zip(point, self.lower, self.upper))

    def at_limit(self, point):
        return self.clearance(point) <= 1e-9

    def contains_feedback(self, point):
        return self.clearance(point) >= -SIDE_MARGIN_M

    def next_target(self, goal, actual, lead=LEAD_M):
        # Shrink the look-ahead near the edge without changing native speed
        # parameters between replacements of an in-progress trajectory.
        limited = limit_translation_lead(goal, actual, lead)
        target = []
        for x, p, lo, hi in zip(actual, limited, self.lower, self.upper):
            clearance = hi-x if p > x else x-lo
            scale = .33+.67*min(1., max(0., clearance/.018))
            target.append(x+(p-x)*scale)
        return self.project(target)


class TopGraspWorkspace:
    """Cartesian grasp area connected to the front (-X) half-ring."""

    def __init__(self, center):
        radius = math.hypot(*center[:2])
        self.inner, self.outer = radius - TOP_SPAN_M, radius + TOP_SPAN_M
        self.low, self.high = center[2] - TOP_SPAN_M, center[2] + TOP_SPAN_M
        self.margin = TOP_MARGIN_M
        self.center = center
        self.cartesian_lower = (center[0]-.010, center[1]-.065, self.low)
        self.cartesian_upper = (center[0]+.034, center[1]+.065, self.high)
        self.lower = tuple(map(min, (-self.outer, -self.outer, self.low), self.cartesian_lower))
        self.upper = tuple(map(max, (0., self.outer, self.high), self.cartesian_upper))

    def cartesian_clearance(self, point):
        return min(min(x-lo, hi-x) for x, lo, hi in zip(point, self.cartesian_lower, self.cartesian_upper))

    def ring_clearance(self, point):
        x, y, z = point
        radius = math.hypot(x, y)
        return min(-x, radius-self.inner, self.outer-radius, z-self.low, self.high-z)

    def project(self, point, previous):
        x, y, z = point
        point = (x, y, min(self.high, max(self.low, z)))
        if max(self.cartesian_clearance(point), self.ring_clearance(point)) >= -1e-9:
            return point
        ring_point = self.project_ring(point, previous)
        if self.cartesian_clearance(previous) >= -1e-9:
            box_point = tuple(np.clip(point, self.cartesian_lower, self.cartesian_upper))
            # At the overlap, a slight overshoot of the ring must not send
            # the target to a distant box face.
            if self.ring_clearance(previous) >= -1e-9:
                return min((box_point, ring_point), key=lambda p: math.dist(point, p))
            return box_point
        return ring_point

    def project_ring(self, point, previous):
        x, y, z = point
        if x > 0:
            x = 0.
            # An outward push through the rear half-plane cannot swap sides.
            if abs(y) < self.inner:
                y = math.copysign(self.inner, previous[1] or y)
        radius = math.hypot(x, y)
        if radius < 1e-9:
            x, y = previous[:2]
            radius = math.hypot(x, y)
            if radius < 1e-9:
                x, y, radius = -1., 0., 1.
        scale = min(self.outer, max(self.inner, radius)) / radius
        return x * scale, y * scale, min(self.high, max(self.low, z))

    def advance(self, goal, previous_hand, hand):
        delta = VRPoseReference.axes.apply(np.subtract(hand, previous_hand))
        return self.project(np.add(goal, delta), goal)

    def at_limit(self, point):
        return max(self.cartesian_clearance(point), self.ring_clearance(point)) <= 1e-9

    def contains_feedback(self, point):
        return max(self.cartesian_clearance(point), self.ring_clearance(point)) >= -self.margin

    def next_target(self, goal, actual, lead=LEAD_M):
        goal_in_box = self.cartesian_clearance(goal) >= -1e-9
        box_clearance = self.cartesian_clearance(actual)
        ring_clearance = self.ring_clearance(actual)
        box_start = box_clearance >= -1e-9 or (
            box_clearance >= -self.margin and box_clearance > ring_clearance)
        if box_start and (goal_in_box or ring_clearance < -1e-9):
            # Both points in the box take a straight path. An outbound ring
            # target keeps heading for the overlap until the arm enters it.
            destination = goal if goal_in_box else (*self.center[:2], goal[2])
            p = tuple(np.clip(limit_translation_lead(destination, actual, lead),
                              self.cartesian_lower, self.cartesian_upper))
            if math.dist(p, actual) > lead+1e-9:
                return tuple(np.clip(actual, self.cartesian_lower, self.cartesian_upper))
            return p
        if goal_in_box and self.ring_clearance(goal) < -1e-9:
            # Approach through the ring side of the same overlap.
            goal = (*self.center[:2], goal[2])
        candidate = limit_translation_lead(goal, actual, lead)
        if math.hypot(*candidate[:2]) >= self.inner:
            return self.project_ring(candidate, actual)
        # A chord through the inner radius can project back onto the same
        # point at opposite edges. Walk the front arc in that case.
        radius = math.hypot(*actual[:2])
        end_radius = math.hypot(*goal[:2])
        heading = math.atan2(actual[1], max(0., -actual[0]))
        turn = math.atan2(goal[1], -goal[0])-heading
        rise = goal[2]-actual[2]
        distance = math.hypot(end_radius-radius, turn*max(radius, end_radius), rise)
        fraction = lead/max(lead, distance)
        radius += fraction*(end_radius-radius)
        heading += fraction*turn
        return self.project_ring((-radius*math.cos(heading), radius*math.sin(heading),
                                  actual[2]+fraction*rise), actual)


def grasp_orientations(ready_q):
    side = Rotation.from_quat(ready_q).apply([0, 0, 1])
    horizontal = side.copy()
    horizontal[2] = 0
    if np.linalg.norm(horizontal) < .99:
        raise ValueError("grasp_ready_requires_horizontal_tool")
    horizontal /= np.linalg.norm(horizontal)
    up = np.array([0., 0., 1.])
    across = np.cross(up, horizontal)
    # The LM3 model opens along flange Y (GLB tool Z). Both presets
    # keep that axis lateral while changing the direction of approach.
    return tuple(
        tuple(Rotation.from_matrix(np.column_stack((np.cross(across, axis), across, axis))).as_quat())
        for axis in (side, -up)
    )


def limit_translation_lead(goal, actual, lead=LEAD_M):
    delta = np.subtract(goal, actual)
    return tuple(np.add(actual, delta * min(1., lead / max(lead, np.linalg.norm(delta)))))


class ArmSweepWorkspace:
    """A front sector swept by joint one from its zero-angle ready frame."""

    lead_m = .020
    top_reach_slope = 1.8

    def __init__(self, center, *, top=False):
        self.lateral_offset = center[1]
        radius = math.hypot(*center[:2])
        self.inner, self.outer = radius-.130, radius+(.040 if top else .060)
        self.low, self.high = center[2]-.100, center[2]+.130
        self.top_reach_knee = radius-.010 if top else None
        self.lower = (-self.outer, -self.outer, self.low)
        self.upper = (self.outer, self.outer, self.high)

    def height_limit(self, radius):
        if self.top_reach_knee is None:
            return self.high
        return self.high-self.top_reach_slope*max(0., radius-self.top_reach_knee)

    def radius_limit(self, height):
        if self.top_reach_knee is None:
            return self.outer
        return min(self.outer, self.top_reach_knee+(self.high-height)/self.top_reach_slope)

    def heading(self, point):
        radius = math.hypot(*point[:2])
        forward = self._forward_at(radius)
        offset = math.atan2(point[1], point[0])-math.atan2(self.lateral_offset, forward)
        return math.atan2(math.sin(offset), math.cos(offset))

    def _forward_at(self, radius):
        # The TCP is laterally offset from the joint-one plane. Extending
        # changes its polar angle even while the joint stays at the same angle.
        return -math.sqrt(max(0., radius**2-self.lateral_offset**2))

    def point(self, heading, radius, height):
        x, y = self._forward_at(radius), self.lateral_offset
        cos, sin = math.cos(heading), math.sin(heading)
        return (x*cos-y*sin, x*sin+y*cos, height)

    def advance(self, goal, previous_sweep, sweep):
        yaw, extension, height = (x-y for x, y in zip(sweep, previous_sweep))
        if yaw == extension == height == 0:
            return goal
        heading = max(-math.pi/2, min(math.pi/2, self.heading(goal)+yaw))
        requested_height = max(self.low, min(self.high, goal[2]+height))
        # A descent can free room to extend and an inward move can free room
        # to lift. Hitting either limit never adds movement on the other axis.
        radius_limit = self.radius_limit(min(goal[2], requested_height))
        radius = max(self.inner, min(radius_limit, math.hypot(*goal[:2])+extension))
        return self.point(heading, radius, min(requested_height, self.height_limit(radius)))

    def clearance(self, point):
        radius = math.hypot(*point[:2])
        return min(radius-self.inner, self.outer-radius, point[2]-self.low, self.height_limit(radius)-point[2],
                   radius*(math.pi/2-abs(self.heading(point))))

    def at_limit(self, point):
        return self.clearance(point) <= 1e-9

    def contains_feedback(self, point):
        return self.clearance(point) >= -TOP_MARGIN_M

    def next_target(self, goal, actual, lead=LEAD_M):
        heading = self.heading(actual)
        turn = self.heading(goal)-heading
        start_x = self._forward_at(math.hypot(*actual[:2]))
        end_x = self._forward_at(math.hypot(*goal[:2]))
        extend = end_x-start_x
        rise = goal[2]-actual[2]
        # Bound path length in the rotating frame, including the coupling
        # between extension and rotation from the flange's lateral offset.
        distance = math.hypot(extend-turn*self.lateral_offset,
                              turn*max(abs(start_x), abs(end_x)), rise)
        fraction = lead/max(lead, distance)
        radius = math.hypot(start_x+fraction*extend, self.lateral_offset)
        return self.point(heading+fraction*turn, radius, actual[2]+fraction*rise)


class GraspTrackingSession:
    feedback_lead_ns = None
    motion_diagnostic_kind = "docker_grasp_target"
    towardj_reply_timeout_s = .2
    mailbox_reply_timeout_ns = ENDPOINT_REPLY_TIMEOUT_NS

    def __init__(self, adapter, binding, *, clock, recorder, authorize):
        self.adapter = adapter
        self.binding = binding
        self.clock = clock
        self.recorder = recorder
        self.authorize = authorize
        self.gate = PositionGate(binding, clock=clock, diagnostic_limits=False)
        self.center, ready_q = adapter.position_model.forward(adapter.settings.teleop_ready_q)
        self.sweep_acceleration = .20
        self.sweep_joint_speed = .60
        self._active_sweep_speed = None
        self.sweep_scale = 1.
        self.sweep_acceleration_monitor = None
        self.grip_xyz = getattr(adapter, "position_grip_xyz_vr", False) is True
        self.grip_start = None
        self._configure_workspaces(ready_q)
        settings = adapter.settings
        margin = settings.joint_limit_margin_rad
        self.kinematics = MdhReferenceModel(
            adapter.position_model.tool, np.add(settings.soft_joint_min_rad, margin),
            np.subtract(settings.soft_joint_max_rad, margin))
        self.grasp_pose = "side"
        self.tool_roll = 0.
        self.phase = "ready"
        self.reason = None
        self.worker = None
        self.closed = False
        self.steps = 0
        self.motion_id = None
        self.mailbox = None
        self.switch = None
        self.tracking = False

    def _configure_workspaces(self, ready_q):
        adapter = self.adapter
        self.orientations = dict(zip(("side", "top"), grasp_orientations(ready_q), strict=True))
        self.workspaces = {"side": SideGraspWorkspace(self.center), "top": TopGraspWorkspace(self.center)}
        if self.grip_xyz:
            # Common Cartesian box for the two presets in the local model.
            box = SideGraspWorkspace(self.center, lower_offset=(-.010,-.050,-.050),
                                     upper_offset=(.034,.050,.040))
            self.workspaces = {"side": box, "top": box}
        if getattr(adapter, "position_arm_sweep_vr", False) is True:
            self.workspaces = {"side": ArmSweepWorkspace(self.center),
                               "top": ArmSweepWorkspace(self.center, top=True)}
            self.configure_sweep(getattr(adapter, "position_arm_sweep_acceleration", .20),
                                 getattr(adapter, "position_arm_sweep_scale", 1.),
                                 getattr(adapter, "position_arm_sweep_joint_speed", .60))

    @property
    def busy(self):
        return self.worker is not None

    def configure_sweep(self, acceleration, scale, joint_speed=.60):
        adapter = self.adapter
        if (acceleration not in SWEEP_WEB_ACCELERATIONS
                or type(scale) not in (int, float) or scale not in SWEEP_MOTION_SCALES
                or type(joint_speed) not in (int, float) or joint_speed not in SWEEP_JOINT_SPEEDS):
            raise ValueError("grasp_invalid_sweep_settings")
        admission = getattr(adapter, "_docker_admission", None)
        isolated = admission and admission.get("port") == 13030 and adapter._docker_test_container
        if joint_speed != .60 and not isolated:
            raise ValueError("grasp_speed_requires_isolated_docker")
        monitor = None
        if acceleration > .20:
            if not isolated:
                raise ValueError("grasp_acceleration_requires_isolated_docker")
            monitor = DockerSweepAccelerationMonitor(acceleration, numeric_epsilon=1e-9)
        elif acceleration < .20:
            monitor = PositionAccelerationMonitor(acceleration, numeric_epsilon=1e-9)
        self.sweep_acceleration = acceleration
        self.sweep_joint_speed = joint_speed
        self.sweep_scale = scale
        self.sweep_acceleration_monitor = monitor

    def view(self):
        return PositionView(self.phase, self.binding.generation, self.steps, self.motion_id, self.reason)

    def check(self):
        self.authorize()
        if (self.closed or getattr(self.recorder, "fatal_error", None)
                or getattr(self.recorder, "dropped_normal_events", 0)):
            raise ValueError("grasp_authority_revoked")
        self.adapter._position_health(self.binding)

    def offer(self, intent):
        self.check()
        if (not intent.session_id.startswith("xr-finite-") or intent.pitch or any(intent.vector)
                or (intent.spin and (intent.spin != 1 or intent.sweep != (0., 0., 0.)))):
            raise ValueError("grasp_requires_xr_position")
        if intent.grasp_pose is not None and (self.busy or self.switch is not None or not self.gate.released):
            raise ValueError("grasp_switch_busy")
        leaving_hold = self.phase == "hold"
        if leaving_hold and intent.kind != "release":
            raise ValueError("grasp_requires_release")
        workspace = self.workspaces[self.grasp_pose]
        if ((intent.sweep is not None and not isinstance(workspace, ArmSweepWorkspace))
                or (intent.hand_pose is not None and isinstance(workspace, ArmSweepWorkspace))):
            raise ValueError("grasp_input_profile_mismatch")
        if (intent.hand_pose is not None or intent.sweep is not None) and (self.switch is not None or self.phase == "draining"):
            raise ValueError("grasp_wait_for_arrival")
        was_released = self.gate.released
        if was_released and intent.sweep is not None:
            if any(intent.sweep):
                raise ValueError("grasp_sweep_requires_zero")
            if self.worker is not None:
                raise ValueError("grasp_wait_for_arrival")
        if (not was_released and intent.sweep is not None and self.gate.latest is not None
                and self.gate.latest.spin != intent.spin):
            raise ValueError("grasp_requires_release")
        self.gate.offer(intent)
        if leaving_hold:
            self.phase = "ready"
            self.reason = None
        if self.grip_xyz and was_released and intent.hand_pose is not None:
            self.grip_start = intent
        if intent.grasp_pose is not None:
            self.switch = intent
        elif intent.kind == "release":
            self.tracking = False
            self.grip_start = None
            if self.mailbox is not None:
                self.mailbox.latest = None
                self.mailbox.release()

    async def advance(self):
        if self.closed or self.worker is not None or self.phase == "fault":
            return
        intent = self.switch or self.gate.latest
        if intent is None or intent.kind == "release" or self.clock()-intent.received_ns >= INPUT_NS:
            if self.switch is not None:
                self.switch = None
                self.gate.released = True
                self.reason = "grasp_switch_input_expired"
            return
        if intent.hand_pose is None and intent.sweep is None and self.switch is None:
            return
        if self.grip_xyz and intent.hand_pose is not None:
            if self.grip_start is None or not 0 <= self.clock()-self.grip_start.received_ns < INPUT_NS:
                self.phase, self.reason = "hold", "position_input_expired"
                return
            intent = self.grip_start
        self.reason = None
        self.phase = "planning"
        self.worker = asyncio.create_task(self.run(intent))

    async def snapshot(self, *, following=False):
        self.check()
        a = self.adapter
        sample = await a._read_snapshot(read_purpose="position_progress")
        self.check()
        # A completed but old simulator read can close out its RPC ownership.
        # Settling still needs timely observations and writes have a 100 ms lease.
        age_limit = a._snapshot_read_timeout_ns("position_progress") if following else GRASP_SETTLING_MAX_AGE_NS
        if not 0 <= self.clock()-sample.captured_ns < age_limit:
            raise ValueError("grasp_feedback_expired")
        self._check_feedback_rates(sample)
        if not self.workspaces[self.grasp_pose].contains_feedback(sample.actual_tcp.p):
            raise ValueError("grasp_workspace")
        if sample.running_motion is not None and sample.running_motion not in self.owned:
            raise ValueError("grasp_foreign_motion")
        self._publish_follow_sample(sample)
        return sample

    def _check_feedback_rates(self, sample):
        monitor = getattr(self, "sweep_acceleration_monitor", None)
        speed = getattr(self, "_active_sweep_speed", None)
        if speed is not None:
            self.adapter._position_feedback_limits(sample, acceleration_monitor=monitor, joint_speed_limit=speed)
        elif monitor is None:
            self.adapter._position_feedback_limits(sample)
        else:
            self.adapter._position_feedback_limits(sample, acceleration_monitor=monitor)

    def _publish_follow_sample(self, sample):
        a = self.adapter
        a._docker_display_sample = None if sample is None else (a._client, self.binding, a._pump.generation, sample)

    @staticmethod
    def quiet(sample):
        return (sample.robot_state.value == "IDLE" and sample.running_motion is None
                and all(abs(v) <= .002 for rates in (sample.actual_qd, sample.target_qd) for v in rates))

    def start_is_quiet(self, sample):
        return self.quiet(sample)

    def orientation_at(self, pose, point, *, roll=None):
        reference = self.orientations[pose]
        workspace = self.workspaces[pose]
        if isinstance(workspace, ArmSweepWorkspace):
            yaw = Rotation.from_rotvec([0., 0., workspace.heading(point)])
            roll = self.tool_roll if roll is None else roll
            orientation = yaw*Rotation.from_quat(reference)
            if roll:
                orientation *= Rotation.from_rotvec([0., 0., roll])
            return tuple(orientation.as_quat())
        return reference

    def wrist_roll(self, point, quaternion):
        reference = Rotation.from_quat(self.orientation_at(self.grasp_pose, point, roll=0.))
        delta = (reference.inv()*Rotation.from_quat(quaternion)).as_quat()
        relative = 2*math.atan2(delta[2], delta[3])-self.tool_roll
        return self.tool_roll+math.atan2(math.sin(relative), math.cos(relative))

    def wrist_command(self, workspace, sample):
        q6 = min(sample.actual_q[5]+WRIST_LEAD_RAD, self.kinematics.upper[5]-1e-6)
        if q6 <= sample.actual_q[5]+.001:
            return None
        joints = (*sample.actual_q[:5], q6)
        model = self.adapter.position_model
        # Verify that a J6-only command stays at the current TCP and rotates
        # about the existing tool axis, including from the prior target.
        for start in (sample.actual_q, sample.target_q):
            for q in np.linspace(start, joints, 5):
                p, orientation = model.forward(q)
                roll = self.wrist_roll(p, orientation)
                if (not workspace.contains_feedback(p) or math.dist(p, sample.actual_tcp.p) > .0005
                        or angle(orientation, self.orientation_at(self.grasp_pose, p, roll=roll)) > ARRIVAL_RAD):
                    return None
        p, orientation = model.forward(joints)
        return Pose(p=p, q=orientation), joints

    async def send(self, method, target, sample, live, *, joints=None, timing=None):
        a = self.adapter
        client = a._client
        entered = False
        entered_ns = None
        entered_performance_ns = None
        sweep = method == "towardj" and isinstance(self.workspaces[self.grasp_pose], ArmSweepWorkspace)
        accel = self.sweep_acceleration if sweep else .20 if method == "towardj" else .10
        speed = self.sweep_joint_speed if sweep else .15

        def enter():
            nonlocal entered, entered_ns, entered_performance_ns
            self.check()
            if not live():
                if timing is not None:
                    timing["native_entry_skipped"] = "input_or_release_before_sdk"
                return False
            if not 0 <= self.clock()-sample.captured_ns < INPUT_NS:
                if timing is not None:
                    timing["native_entry_skipped"] = "feedback_expired_before_sdk"
                return False
            if not self._feedback_matches_entry(sample):
                if timing is not None:
                    timing["native_entry_skipped"] = "feedback_changed_before_sdk"
                return False
            if not a.position_busy:
                a._begin_motion_epoch()
            a.position_busy = True
            a._motion_accepted = a._motion_write_stop_required = True
            self.steps += 1
            client.move_entries += 1
            client.move_returned = False
            entered = True
            entered_ns = self.clock()
            if sweep and timing is not None:
                entered_performance_ns = sample_performance_ns()
            return True

        async def operation():
            motion_id = None
            try:
                native_target = pose_to_lebai(target) if joints is None else list(joints)
                motion_id = await self._invoke_native(
                    client, method, (native_target, accel, speed, 0., 0.), enter)
                if not entered:
                    return None
                if type(motion_id) is not int or not 0 < motion_id < 2**53:
                    raise ValueError("grasp_receipt_unknown")
                client.move_returned = True
                return motion_id
            except BaseException:
                if entered:
                    client.move_unknown = True
                raise
            finally:
                if timing is not None and entered:
                    event = dict(kind=self.motion_diagnostic_kind, **timing,
                        grasp_pose=self.grasp_pose, started_ns=entered_ns, completed_ns=self.clock(),
                        sample_ns=sample.captured_ns, target_p=target.p, requested_joint_speed_radps=speed,
                        requested_joint_acceleration_radps2=accel,
                        motion_id=motion_id if client.move_returned else None)
                    if sweep:
                        # Match the existing host feedback clock, without changing any deadline.
                        event["diagnostic_timing"] = {
                            "clock": "time.perf_counter_ns",
                            "sdk_await_started_ns": entered_performance_ns,
                            "sdk_await_completed_ns": sample_performance_ns(),
                        }
                        if joints is not None:
                            event["requested_joint_target_rad"] = list(joints)
                    a._schedule_sdk_diagnostic(event)

        async with a._sdk_lock:
            motion_id = await a._motion_calls.call(
                method, operation, self.towardj_reply_timeout_s if method=="towardj" else .2,
                revoked=lambda: self.closed or a.position_aborted,
                entered=lambda: entered,
            )
        if motion_id is not None:
            self.motion_id = motion_id
            self.owned = (self.owned + [motion_id])[-8:]
        return motion_id

    def _feedback_matches_entry(self, sample):
        return True

    def _motion_intent_current(self, planned_intent):
        return True

    async def _invoke_native(self, client, method, args, enter):
        if enter():
            return await getattr(client.native, method)(*args)
        return None

    async def run(self, intent):
        a = self.adapter
        self.owned = []
        self.motion_id = None
        self._active_sweep_speed = self.sweep_joint_speed if getattr(intent, "sweep", None) is not None else None
        monitor = getattr(self, "sweep_acceleration_monitor", None)
        if monitor is not None:
            monitor.reset()
        try:
            start = await self.snapshot()
            if not self.start_is_quiet(start) or angle(start.actual_tcp.q, self.orientation_at(self.grasp_pose, start.actual_tcp.p)) > ARRIVAL_RAD:
                raise ValueError("grasp_requires_fixed_pose")
            if intent.grasp_pose is not None:
                await self.change_pose(intent, start)
            else:
                await self.follow(intent, start)
            a.position_busy = a._motion_accepted = a._motion_write_stop_required = False
            self.phase = "hold" if self.reason == "position_input_expired" else "ready"
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            if self.closed and not a._motion_calls.unknown_methods and not a._snapshot_calls.unknown_methods:
                return
            self.phase = "fault"
            self.reason = (str(exc) if isinstance(exc, (ValueError, RuntimeError))
                           and str(exc).startswith(("grasp_", "position_", "endpoint_"))
                           else "grasp_execution_failed")
            if a._motion_calls.unknown_methods:
                a._latched_fault = self.reason = "stop_unverified"
        finally:
            self._active_sweep_speed = None
            self.switch = None
            self.grip_start = None
            self.tracking = False
            if self.gate.latest is not None:
                self.gate.latest = None
                self.gate.released = True
            self.mailbox = None
            self._publish_follow_sample(None)
            self.worker = None

    def goal_joints(self, workspace, goal, sample):
        joints = None
        if isinstance(workspace, ArmSweepWorkspace):
            turn = workspace.heading(goal.p)-workspace.heading(sample.actual_tcp.p)
            sweep_joints = (sample.actual_q[0]+turn, *sample.actual_q[1:])
            p, q = self.adapter.position_model.forward(sweep_joints)
            if (math.dist(p, goal.p) <= .00005 and angle(q, goal.q) <= math.radians(.25)
                    and all(lo <= x <= hi for lo, x, hi in zip(
                        self.kinematics.lower, sweep_joints, self.kinematics.upper))):
                joints = sweep_joints
        if joints is None:
            try:
                joints = self.kinematics.inverse(goal, sample.actual_q, local_limit=.10)
            except ValueError:
                return None
        if max(abs(x-y) for x, y in zip(joints, sample.actual_q)) > .10:
            return None
        # Check both the reported and commanded joint states as possible
        # starts of this short replacement in the controller.
        path = np.concatenate([np.linspace(start, joints, 5) for start in (sample.actual_q, sample.target_q)])
        model = self.adapter.position_model
        sweep = isinstance(workspace, ArmSweepWorkspace)
        if sweep and type(model) is MdhPositionModel and getattr(self.adapter, "position_arm_sweep_aligned_feedback", False) is True:
            poses = nominal_forward_batch(path, model.tool)
        else:
            poses = map(model.forward, path)
        for p, orientation in poses:
            expected = self.orientation_at(self.grasp_pose, p) if sweep else goal.q
            if not workspace.contains_feedback(p) or angle(orientation, expected) > ARRIVAL_RAD:
                return None
        return tuple(map(float, joints))

    def tracking_lead(self, workspace, goal, actual):
        if isinstance(workspace, ArmSweepWorkspace):
            # Retain the 20 mm lead through 0.30. Shorten higher-rate targets
            # progressively to 14 mm at 0.60 to reduce travel after release.
            baseline = workspace.lead_m - .02*max(0., min(self.sweep_acceleration, .60)-.30)
            baseline = min(baseline, getattr(workspace, "translation_lead_cap_m", baseline))
            sideways_lead = getattr(getattr(self, "adapter", None), "position_arm_sweep_sideways_lead_mm", 14) / 1000
            if sideways_lead > baseline:
                radius = math.hypot(*actual[:2])
                sideways = radius * (workspace.heading(goal) - workspace.heading(actual))
                radial_vertical = math.hypot(math.hypot(*goal[:2]) - radius, goal[2] - actual[2])
                if sideways:
                    # Interpolate the limit by direction without increasing the
                    # radial or vertical lead on pure translation along either axis.
                    return math.hypot(sideways, radial_vertical) / math.hypot(
                        sideways / sideways_lead, radial_vertical / baseline)
            return baseline
        return .008 if getattr(self, "grip_xyz", False) else LEAD_M

    def next_command(self, workspace, goal_position, orientation, sample):
        # A short move can require very different joint travel depending on
        # where the arm is. Try a shorter move without relaxing the joint cap.
        maximum = self.tracking_lead(workspace, goal_position, sample.actual_tcp.p)
        for lead in (maximum, maximum/2, maximum/4):
            p = workspace.next_target(goal_position, sample.actual_tcp.p, lead)
            if math.dist(p, sample.actual_tcp.p) > lead+1e-9:
                continue
            goal = Pose(p=p, q=self.orientation_at(self.grasp_pose, p) if isinstance(workspace, ArmSweepWorkspace) else orientation)
            joints = self.goal_joints(workspace, goal, sample)
            if joints is not None:
                return goal, joints
        return None

    def _sweep_feedback_read_lead(self, read_ns):
        return min(SWEEP_MAX_FEEDBACK_LEAD_NS,
                   max(self.feedback_lead_ns, read_ns+SWEEP_FEEDBACK_WAKE_RESERVE_NS))

    @staticmethod
    def _sweep_target_changed(proposed, previous, intent, previous_intent, *, allow_fine):
        distance = math.dist(proposed, previous)
        if distance >= SWEEP_TARGET_DELTA_M:
            return True
        if not allow_fine or distance < SWEEP_FINE_TARGET_DELTA_M:
            return False
        intent_distance = math.dist(intent, previous_intent)
        if intent_distance < SWEEP_FINE_TARGET_DELTA_M:
            return False
        # A small replacement must follow a new mapped hand displacement.
        # Feedback progress alone can move the proposed target while the hand
        # stays still, or move it temporarily against a hand reversal.
        dot = sum((p-q)*(a-b) for p,q,a,b in zip(proposed, previous, intent, previous_intent, strict=True))
        return dot >= .8*distance*intent_distance

    def sweep_aim(self, workspace, sample, goal, previous):
        return goal

    async def follow(self, initial, start):
        a = self.adapter
        orientation = self.orientations[self.grasp_pose]
        workspace = self.workspaces[self.grasp_pose]
        sweep = isinstance(workspace, ArmSweepWorkspace)
        wrist = sweep and initial.spin == 1
        blocks = Counter() if sweep and not wrist else None
        align_feedback = sweep and not wrist and getattr(a, "position_arm_sweep_aligned_feedback", False) is True
        mailbox = self.mailbox = EndpointMailbox(
            initial.session_id, initial.generation,
            tuple(x-.008 for x in workspace.lower), tuple(x+.008 for x in workspace.upper),
            reply_timeout_ns=self.mailbox_reply_timeout_ns,
        )
        self.tracking = not self.gate.released
        self.phase = "executing"
        last_dispatch = -SEND_PERIOD_NS
        last_seq = -1
        target = start.actual_tcp
        target_joints = None
        goal_position = tuple(target.p)
        last_sent_intent = goal_position
        previous_input = (0., 0., 0.) if sweep else initial.hand_pose.p
        first_sample = start if sweep else None
        feedback_lead_ns = self.feedback_lead_ns if align_feedback else None
        allow_fine = feedback_lead_ns is not None
        while self.tracking:
            if first_sample is None and feedback_lead_ns is not None:
                # Start the next read soon enough for the slot, while keeping
                # its age within the original write budget.
                read_due = last_dispatch + SEND_PERIOD_NS - feedback_lead_ns
                delay_ns = read_due - self.clock()
                if delay_ns > 0:
                    await asyncio.sleep(delay_ns/1e9)
                    if not self.tracking:
                        break
            # Keep presentation polling out of the sweep feedback-to-write window.
            page_owner = a._hold_page_reads() if sweep else None
            try:
                if first_sample is not None:
                    sample, first_sample = first_sample, None
                else:
                    started_read = self.clock() if feedback_lead_ns is not None else None
                    sample = await self.snapshot(following=True)
                    if started_read is not None:
                        feedback_lead_ns = self._sweep_feedback_read_lead(self.clock()-started_read)
                if angle(sample.actual_tcp.q, self.orientation_at(self.grasp_pose, sample.actual_tcp.p)) > math.radians(3):
                    raise ValueError("grasp_orientation_drift")
                now = self.clock()
                next_dispatch = last_dispatch + SEND_PERIOD_NS
                if (align_feedback and self.tracking and now < next_dispatch
                        and next_dispatch-sample.captured_ns < INPUT_NS-SWEEP_PLANNING_RESERVE_NS):
                    # A second owned read can straddle the dispatch slot. Use
                    # this original sample only if there is time left to plan.
                    await asyncio.sleep((next_dispatch-now)/1e9)
                    now = self.clock()
                current = self.gate.latest
                if not self.tracking or current is None:
                    break
                if (current.sweep if sweep else current.hand_pose) is None or now-current.received_ns >= 500_000_000:
                    self.reason = "position_input_expired"
                    break
                if sweep and bool(current.spin) != wrist:
                    raise ValueError("grasp_requires_release")
                if now-sample.captured_ns >= INPUT_NS:
                    self.reason = "grasp_feedback_wait"
                    if blocks is not None:
                        blocks["feedback_expired_before_plan"] += 1
                    await asyncio.sleep(.005)
                    continue
                fresh = 0 <= now-current.received_ns < INPUT_NS
                if not fresh and blocks is not None:
                    blocks["input_expired_before_plan"] += 1
                if fresh and current.seq > last_seq:
                    # Consume the excess hand displacement at the limit so the
                    # next inward sample takes effect without crossing a dead zone.
                    value = current.sweep if sweep else current.hand_pose.p
                    if sweep and self.sweep_scale != 1.:
                        value = tuple(v*self.sweep_scale for v in value)
                    goal_position = workspace.advance(goal_position, previous_input, value)
                    previous_input = value
                    last_seq = current.seq
                    self.reason = "grasp_workspace_limit" if workspace.at_limit(goal_position) else None
                elif self.reason == "grasp_feedback_wait":
                    self.reason = "grasp_workspace_limit" if workspace.at_limit(goal_position) else None
                if (fresh and now-last_dispatch >= SEND_PERIOD_NS
                        and current.seq > mailbox.last_seq):
                    aim = self.sweep_aim(workspace, sample, goal_position, target.p) if sweep and not wrist else goal_position
                    maximum = self.tracking_lead(workspace, aim, sample.actual_tcp.p)
                    p = workspace.next_target(aim, sample.actual_tcp.p, maximum)
                    if wrist or self._sweep_target_changed(p, target.p, goal_position, last_sent_intent,
                                                            allow_fine=allow_fine):
                        previous_dispatch = last_dispatch
                        last_dispatch = now
                        if wrist:
                            command = self.wrist_command(workspace, sample)
                        else:
                            command = self.next_command(workspace, aim, orientation, sample)
                        if command is None:
                            self.reason = "grasp_kinematic_limit"
                            if blocks is not None:
                                blocks["kinematic_limit"] += 1
                            await asyncio.sleep(.005)
                            continue
                        goal, joints = command
                        now = self.clock()
                        delta = (self.wrist_roll(goal.p, goal.q)-self.tool_roll if wrist
                                 else math.dist(goal.p, target.p))
                        target_changed = (delta >= .001 if wrist else self._sweep_target_changed(
                            goal.p, target.p, goal_position, last_sent_intent, allow_fine=allow_fine))
                        if not target_changed:
                            if blocks is not None:
                                blocks["planned_target_below_min_delta"] += 1
                            await asyncio.sleep(.005)
                            continue
                        if now-current.received_ns >= INPUT_NS:
                            if blocks is not None:
                                blocks["input_expired_after_plan"] += 1
                            await asyncio.sleep(.005)
                            continue
                        mailbox.offer(current.session_id, current.generation, current.seq, current.received_ns, goal, now)
                        item = mailbox.take(now)
                        timing = dict(generation=self.binding.generation, input_seq=item.seq,
                                      input_ns=item.captured_ns, plan_started_ns=last_dispatch,
                                      plan_completed_ns=now, desired_p=goal_position)
                        if getattr(a,"position_real_grasp_controls",False):
                            timing["tool_spin"] = wrist
                            if getattr(a,"ar60_enabled",False) and not wrist:
                                timing.update(lead_profile=self.lead_profile, lead_limit_mm=1000*maximum,
                                    commanded_distance_mm=1000*math.dist(sample.actual_tcp.p,goal.p),
                                    brake_aim=aim if self.aim_kind=="brake" else None,
                                    lead_kind=self.aim_kind)
                        if blocks is not None:
                            timing["blocks_after_previous_target"] = dict(blocks)
                            timing["target_delta_m"] = delta
                        motion = await self.send("towardj", item.pose, sample,
                            lambda: self.tracking and not self.gate.released
                            and 0 <= self.clock()-item.captured_ns < INPUT_NS
                            and self._motion_intent_current(current),
                            joints=joints, timing=timing)
                        if motion is None:
                            mailbox.inflight = None
                            skipped = timing.get("native_entry_skipped", "entry_skipped")
                            if blocks is not None:
                                blocks[skipped] += 1
                            latest = self.gate.latest
                            input_replaced = (skipped == "input_or_release_before_sdk"
                                and self.tracking and not self.gate.released
                                and latest is not None and latest.seq > item.seq)
                            if align_feedback and (input_replaced or skipped in (
                                    "feedback_expired_before_sdk", "feedback_changed_before_sdk")):
                                # Nothing reached the controller. Keep cadence
                                # anchored to the prior slot; the mailbox still
                                # requires a new input sequence and fresh read.
                                last_dispatch = previous_dispatch
                        else:
                            if blocks is not None:
                                blocks.clear()
                            mailbox.returned(item.seq, motion, self.clock())
                            if mailbox.fault:
                                a._latched_fault = "stop_unverified"
                                raise ValueError("grasp_receipt_unknown")
                            target = mailbox.final_pose
                            target_joints = joints
                            last_sent_intent = goal_position
                            if wrist:
                                self.tool_roll = self.wrist_roll(target.p, target.q)
                    elif blocks is not None:
                        blocks["target_below_min_delta"] += 1
            finally:
                if page_owner is not None:
                    a._release_page_reads(page_owner)
            await asyncio.sleep(.005)
        self.tracking = False
        if self.motion_id is not None:
            await self.settle(target, timeout=5., goal_joints=target_joints)

    async def change_pose(self, intent, start):
        desired = intent.grasp_pose
        if desired == self.grasp_pose:
            return
        workspace = self.workspaces[desired]
        if (not workspace.contains_feedback(start.actual_tcp.p)
                or (isinstance(workspace, ArmSweepWorkspace) and abs(workspace.heading(start.actual_tcp.p)) > math.radians(5))):
            self.reason = "grasp_switch_return_to_side_zone"
            return
        a = self.adapter
        target = Pose(p=start.actual_tcp.p, q=self.orientation_at(desired, start.actual_tcp.p, roll=0.))
        curve = Slerp([0, 1], Rotation.from_quat([start.actual_tcp.q, target.q]))
        seed = start.actual_q
        for rotation in curve(np.linspace(0, 1, 13)[1:]):
            pose = Pose(p=target.p, q=tuple(rotation.as_quat()))
            try:
                raw = await a._position_math("kinematics_inverse",
                    lambda: a._client.kinematics_inverse(pose_to_lebai(pose), list(seed)), self.check)
            except TypeError:
                if a._snapshot_calls.unknown_methods:
                    raise
                self.reason = "grasp_switch_unreachable"
                return
            joints = joint_vector(raw, "grasp_switch_unreachable")
            if not a._joints_inside_limits(joints) or max(abs(x-y) for x,y in zip(seed,joints)) > .35:
                self.reason = "grasp_switch_unreachable"
                return
            p, q = a.position_model.forward(joints)
            if math.dist(p, target.p) > ARRIVAL_M or angle(q, pose.q) > ARRIVAL_RAD:
                self.reason = "grasp_switch_unreachable"
                return
            seed = joints
        # Presentation reads can yield during the final read and write pair.
        # The SDK still checks the original feedback lifetime before entry.
        page_owner = a._hold_page_reads()
        try:
            sample = await self.snapshot()
            if (not self.quiet(sample) or math.dist(sample.actual_tcp.p, target.p) > .0001
                    or angle(sample.actual_tcp.q, start.actual_tcp.q) > .001):
                self.reason = "grasp_switch_start_changed"
                return
            if await self.send("movel", target, sample, lambda: self.switch is intent) is None:
                self.reason = "grasp_switch_feedback_expired"
                return
        finally:
            a._release_page_reads(page_owner)
        await self.settle(target, timeout=20., fixed_position=True)
        self.grasp_pose = desired
        self.tool_roll = 0.

    def _settled_offset(self, sample, goal_joints, distance):
        return None

    def _release_has_stable_position_candidate(self, sample, goal_joints, distance):
        return False

    async def _settle_snapshot(self, *, released_target):
        return await self.snapshot()

    async def settle(self, target, *, timeout, fixed_position=False, goal_joints=None):
        self.phase = "draining"
        started = self.clock()
        stable_since = None
        offset_anchor = None
        while self.clock()-started < timeout*1_000_000_000:
            sample = await self._settle_snapshot(released_target=goal_joints is not None and not fixed_position)
            if sample is None:
                stable_since = None
                offset_anchor = None
                await asyncio.sleep(.04)
                continue
            distance = math.dist(sample.actual_tcp.p, target.p)
            if fixed_position and distance > .003:
                raise ValueError("grasp_switch_tcp_drift")
            offset = None
            verify_drift = (goal_joints is not None and not fixed_position
                and self._release_has_stable_position_candidate(sample, goal_joints, distance))
            acceptable = (self.quiet(sample) or verify_drift) and angle(sample.actual_tcp.q, target.q) <= ARRIVAL_RAD
            if acceptable and distance > ARRIVAL_M and goal_joints is not None and not fixed_position:
                offset = self._settled_offset(sample, goal_joints, distance)
            if acceptable and (distance <= ARRIVAL_M or offset is not None):
                if offset is not None or verify_drift:
                    policy = COARSE_GRASP_ARRIVAL
                    if (offset_anchor is None
                            or math.dist(sample.actual_tcp.p, offset_anchor.actual_tcp.p) > policy.stable_tcp_drift_m
                            or max(abs(a-b) for a,b in zip(sample.actual_q, offset_anchor.actual_q, strict=True))
                               > policy.stable_joint_drift_rad
                            or angle(sample.actual_tcp.q, offset_anchor.actual_tcp.q) > policy.stable_joint_drift_rad):
                        offset_anchor = sample
                        stable_since = None
                elif offset_anchor is not None:
                    offset_anchor = None
                    stable_since = None
                if stable_since is None:
                    stable_since = sample.captured_ns
                elif sample.captured_ns-stable_since >= 200_000_000:
                    if offset is not None:
                        self.adapter._schedule_sdk_diagnostic(dict(kind="real_sweep_settled_offset",
                            generation=self.binding.generation, motion_id=self.motion_id, **offset))
                    return
            else:
                stable_since = None
                offset_anchor = None
            await asyncio.sleep(.04)
        raise ValueError("grasp_arrival_timeout")

    async def abort(self, reason):
        self.closed = True
        self.gate.revoke(str(reason))
        worker = self.worker
        if worker is not None:
            # Reads already entered on the SDK must return under their own
            # deadlines. check() blocks any new work, including motion entry.
            await asyncio.shield(worker)


class DockerGraspSession(GraspTrackingSession):
    def __init__(self, adapter, binding, **kwargs):
        from app.robots.finite_position_docker import DockerFinitePositionAdapter

        if (type(adapter) is not DockerFinitePositionAdapter or not adapter._docker_native
                or adapter._docker_admission is None or adapter.settings.ip != "127.0.0.1"):
            raise ValueError("grasp_requires_admitted_simulator")
        super().__init__(adapter, binding, **kwargs)
