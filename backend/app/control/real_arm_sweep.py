"""Relative XR sweep into the real finite-position commissioning envelope."""
import asyncio
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from app.control.docker_grasp_session import (
    GRASP_SETTLING_MAX_AGE_NS,
    ARRIVAL_M, ARRIVAL_RAD, WRIST_LEAD_RAD, ArmSweepWorkspace, DockerSweepAccelerationMonitor,
    GraspTrackingSession, SWEEP_MOTION_SCALES, grasp_orientations,
)
from app.control.finite_position_session import FinitePositionSession
from app.control.finite_position_types import INPUT_NS
from app.robots.finite_position_plan import angle
from app.robots.lebai_codec import joint_vector, pose_to_lebai
from app.schemas.messages import BackendState, Pose

SWEEP_SHORT_GAP_NS = 250_000_000
REAL_SWEEP_TOWARDJ_REPLY_TIMEOUT_S = 1.
SWEEP_FEEDBACK_LEAD_NS = 25_000_000
SWEEP_SETTLED_OFFSET_M = .005
SWEEP_SETTLED_JOINT_RAD = math.radians(.35)
SWEEP_EDGE_RESERVE_M = .004
# Measured overshoot eligible for a verified pause, never a command allowance.
SWEEP_EDGE_PAUSE_MAX_M = .003
READY_RETURN_PATH_SAMPLES = 201
READY_RETURN_PATH_JOINT_TOLERANCE_RAD = .005
READY_RETURN_PATH_TCP_PADDING_M = .003


class ArmSweepGoal:
    """Integrate the same yaw, radius and height input in a fixed site box."""

    def __init__(self, origin, orientation, ready_yaw, lower, upper, *, ready=None):
        self.origin = tuple(origin)
        self.orientation = Rotation.from_quat(orientation)
        self.position = self.origin
        self.previous = (0., 0., 0.)
        ready = self.origin if ready is None else ready
        self.workspace = SiteArmSweepWorkspace(ready, ready_yaw, lower, upper)
        self.origin_heading = self.workspace.heading(self.origin)
        if not self.workspace.contains_feedback(self.origin):
            raise ValueError('position_workspace')

    def offer(self, sweep):
        self.position = self.workspace.advance(self.position, self.previous, sweep)
        self.previous = sweep

    def step(self, actual, limit):
        target = self.workspace.next_target(self.position, actual, limit)
        distance = math.dist(actual, target)
        if distance < .0015:
            raise ValueError('position_sweep_deadband')
        if distance > limit+1e-9 or not self.workspace.contains_feedback(target):
            raise ValueError('position_workspace')
        turn = self.workspace.heading(target)-self.origin_heading
        orientation = Rotation.from_euler('z', turn)*self.orientation
        return target, tuple(map(float, orientation.as_quat()))


class SiteArmSweepWorkspace(ArmSweepWorkspace):
    """Use the shared polar geometry inside the site's absolute TCP box."""

    translation_lead_cap_m = .014

    def __init__(self, center, ready_yaw, lower, upper, *, use_site_box=False, edge_reserve_m=0.):
        self.frame = Rotation.from_euler('z', ready_yaw)
        if self.frame.inv().apply(center)[0] >= 0:
            self.frame = Rotation.from_euler('z', ready_yaw+math.pi)
        self.inverse_frame = self.frame.inv()
        self.sector = ArmSweepWorkspace(self.inverse_frame.apply(center))
        self.lower, self.upper = lower, upper
        self._command_lower = tuple(lo+edge_reserve_m for lo in lower)
        self._command_upper = tuple(hi-edge_reserve_m for hi in upper)
        self._edge_reserve_m = edge_reserve_m
        if any(lo>=hi for lo,hi in zip(self._command_lower,self._command_upper,strict=True)):
            raise ValueError('position_workspace_edge_reserve')
        if use_site_box:
            # Use the whole configured site box. The radial interval only
            # describes the box and the reach of the offset polar frame.
            self.sector.inner = abs(self.sector.lateral_offset)
            self.sector.outer = math.hypot(*(max(abs(lo), abs(hi))
                                             for lo, hi in zip(lower[:2], upper[:2], strict=True)))
            self.sector.low, self.sector.high = lower[2], upper[2]

    def advance(self, goal, previous_sweep, sweep):
        yaw, extension, height = (value-previous for value, previous in zip(sweep, previous_sweep, strict=True))
        lower,upper=self._command_bounds(goal)
        if yaw:
            origin=goal
            start_heading = self.heading(goal)
            end_heading = max(-math.pi/2, min(math.pi/2, start_heading+yaw))
            goal = self._clip_yaw(goal, end_heading-start_heading,lower,upper)
            if self._edge_reserve_m and extension and abs(self.heading(goal)-end_heading)>1e-9:
                # Rotation alone can be blocked at a face while simultaneous
                # inward extension makes the full polar endpoint tangential.
                local=self.sector.advance(self.inverse_frame.apply(origin),(0.,0.,0.),(yaw,extension,0.))
                candidate=(*self.frame.apply(local)[:2],origin[2])
                if all(lo-1e-12<=p<=hi+1e-12 for p,lo,hi in zip(candidate,lower,upper,strict=True)):
                    goal=tuple(max(lo,min(hi,p)) for p,lo,hi in zip(candidate,lower,upper,strict=True))
                    extension=0.
        if extension:
            local = self.inverse_frame.apply(goal)
            extended = self.sector.advance(local, (0., 0., 0.), (0., extension, 0.))
            destination = tuple(map(float, self.frame.apply(extended)))
            # At fixed yaw the extension path is a straight line.
            fraction = 1.
            for start, end, lo, hi in zip(goal[:2], destination[:2], lower[:2], upper[:2], strict=True):
                if end < lo:
                    fraction = min(fraction, (lo-start)/(end-start))
                elif end > hi:
                    fraction = min(fraction, (hi-start)/(end-start))
            goal = tuple(max(lo, min(hi, start+fraction*(end-start)))
                         for start, end, lo, hi in zip(goal, destination, lower, upper, strict=True))
        if height:
            goal = (*goal[:2], max(self.sector.low, min(self.sector.high, goal[2]+height)))
            goal = (*goal[:2], max(lower[2], min(upper[2], goal[2])))
        return goal

    def _command_bounds(self,start):
        if not self._edge_reserve_m:
            return self.lower,self.upper
        # From a measured start in the reserve, permit sliding and retreat
        # while preventing the next intent from increasing the excursion.
        lower=tuple(max(floor,min(lo,x)) for floor,lo,x in zip(self.lower,self._command_lower,start,strict=True))
        upper=tuple(min(ceiling,max(hi,x)) for ceiling,hi,x in zip(self.upper,self._command_upper,start,strict=True))
        return lower,upper

    def _clip_yaw(self, goal, yaw, lower, upper):
        x, y, z = goal
        polar = math.atan2(y, x)
        # X and Y are monotone between successive quarter turns. Check
        # their extrema in travel order so an in-bounds endpoint cannot
        # hide an earlier crossing of a box face.
        lo, hi = sorted((polar, polar+yaw))
        quarter = math.pi/2
        extrema = [index*quarter-polar for index in range(math.floor(lo/quarter)+1, math.ceil(hi/quarter))]
        angles = sorted(extrema, reverse=yaw < 0) + [yaw]

        def point(turn):
            cos, sin = math.cos(turn), math.sin(turn)
            return (x*cos-y*sin, x*sin+y*cos, z)

        last_turn, last_point = 0., goal
        for turn in angles:
            candidate = point(turn)
            if not self._inside_box(candidate,lower,upper):
                for _ in range(32):
                    middle = (last_turn+turn)/2
                    candidate = point(middle)
                    if self._inside_box(candidate,lower,upper):
                        last_turn, last_point = middle, candidate
                    else:
                        turn = middle
                break
            last_turn, last_point = turn, candidate
        return last_point

    @staticmethod
    def _inside_box(point, lower, upper):
        return all(lo <= x <= hi for x, lo, hi in zip(point, lower, upper, strict=True))

    def heading(self, point):
        return self.sector.heading(self.inverse_frame.apply(point))

    def clearance(self, point):
        margins = [min(x-lo, hi-x) for x, lo, hi in zip(point, self._command_lower, self._command_upper, strict=True)]
        return min(*margins, self.sector.clearance(self.inverse_frame.apply(point)))

    def contains_feedback(self, point):
        return (self._inside_box(point,self.lower,self.upper)
                and self.sector.contains_feedback(self.inverse_frame.apply(point)))

    def next_target(self, goal, actual, lead=.014):
        local = self.sector.next_target(self.inverse_frame.apply(goal), self.inverse_frame.apply(actual), lead)
        target = tuple(map(float, self.frame.apply(local)))
        if self._edge_reserve_m:
            lower,upper=self._command_bounds(actual)
            return tuple(max(lo,min(hi,p)) for p,lo,hi in zip(target,lower,upper,strict=True))
        # Undo sub-picometre roundoff from the frame transforms at a box
        # face. Measured positions still use the exact configured bounds.
        return tuple(max(lo, min(hi, p)) if lo-1e-12 <= p <= hi+1e-12 else p
                     for p, lo, hi in zip(target, self.lower, self.upper, strict=True))


def tcp_box_excursion_m(point, lower, upper):
    nearest = tuple(min(hi, max(lo, x)) for x, lo, hi in zip(point, lower, upper, strict=True))
    return math.dist(point, nearest)


def make_real_sweep_workspace(settings, center):
    return SiteArmSweepWorkspace(
        center, settings.teleop_ready_q[0], settings.startup_tcp_min_m,
        settings.startup_tcp_max_m, use_site_box=True, edge_reserve_m=SWEEP_EDGE_RESERVE_M,
    )


def ar_sweep_bounds(settings, model):
    """Nominal display geometry. The motion planner still checks each target."""
    center, _ = model.forward(settings.teleop_ready_q)
    workspace = make_real_sweep_workspace(settings, center)
    sector = workspace.sector
    angles = [math.pi*(index/64-.5) for index in range(65)]

    def point(heading, radius):
        tool = sector.point(heading, radius, 0.)
        return tuple(map(float, workspace.frame.apply(tool)[:2]))

    outline = [point(angle, sector.outer) for angle in angles]
    if sector.inner > 0:
        outline.extend(point(angle, sector.inner) for angle in reversed(angles))
    else:
        outline.append((0., 0.))
    return dict(min_m=workspace.lower, max_m=workspace.upper, sweep_xy_m=outline)


def check_ready_return_paths(settings, model, starts):
    """Check nominal joint interpolation from each measured start to the fixed ready pose."""
    import numpy as np
    from app.digital_twin.docker_kinematics import nominal_forward_batch

    target = settings.teleop_ready_q
    center, _ = model.forward(target)
    workspace = SiteArmSweepWorkspace(center, target[0], settings.startup_tcp_min_m,
                                      settings.startup_tcp_max_m)
    margin = settings.joint_limit_margin_rad
    for start in starts:
        for joints in (start, target):
            if any(not lo+margin <= q <= hi-margin for q,lo,hi in zip(
                    joints, settings.soft_joint_min_rad, settings.soft_joint_max_rad, strict=True)):
                raise ValueError('ready_return_joint_limits')
        if any(workspace.clearance(p)<0 for p,_ in nominal_forward_batch(
                np.linspace(start, target, READY_RETURN_PATH_SAMPLES), model.tool)):
            raise ValueError('ready_return_path_outside_workspace')
    return workspace


@dataclass(frozen=True)
class ReadyReturnPath:
    start: tuple[float, ...]
    target: tuple[float, ...]
    model_sha256: str
    tcp_min_m: tuple[float, ...]
    tcp_max_m: tuple[float, ...]
    certified_cells: int = 0

    def contains_tcp(self, pose: Pose) -> bool:
        return all(lo <= p <= hi for p, lo, hi in zip(pose.p, self.tcp_min_m, self.tcp_max_m, strict=True))

    def contains_joints(self, joints) -> bool:
        if self.certified_cells:
            tol=READY_RETURN_PATH_JOINT_TOLERANCE_RAD
            return all(min(a,b)-tol<=q<=max(a,b)+tol
                       for q,a,b in zip(joints,self.start,self.target,strict=True))
        # The six joint intervals must admit one common progress fraction.
        lo, hi = 0., 1.
        for q, start, end in zip(joints, self.start, self.target, strict=True):
            offset, delta = q-start, end-start
            tol = READY_RETURN_PATH_JOINT_TOLERANCE_RAD
            if delta == 0:
                if abs(offset) > tol:
                    return False
                continue
            a, b = sorted(((offset-tol)/delta, (offset+tol)/delta))
            lo, hi = max(lo, a), min(hi, b)
            if lo > hi:
                return False
        return True


def bind_ready_return_path(settings, model, start, *, independent_progress=False) -> ReadyReturnPath:
    from app.digital_twin.docker_kinematics import nominal_forward_batch

    start = joint_vector(start, 'ready_return_start')
    target = settings.teleop_ready_q
    margin = settings.joint_limit_margin_rad
    for joints in (start, target):
        if any(not lo+margin <= q <= hi-margin for q, lo, hi in zip(
                joints, settings.soft_joint_min_rad, settings.soft_joint_max_rad, strict=True)):
            raise ValueError('ready_return_joint_limits')
    center, _ = model.forward(target)
    workspace = SiteArmSweepWorkspace(center, target[0], settings.startup_tcp_min_m,
                                      settings.startup_tcp_max_m, use_site_box=True)
    if not workspace.contains_feedback(center):
        raise ValueError('ready_return_target_outside_workspace')
    if independent_progress:
        return _bind_independent_ready_return(settings,model,start,target)
    positions = [p for p, _ in nominal_forward_batch(
        np.linspace(start, target, READY_RETURN_PATH_SAMPLES), model.tool)]
    axes = tuple(zip(*positions, strict=True))
    pad = READY_RETURN_PATH_TCP_PADDING_M
    return ReadyReturnPath(start, target, model.model_sha256,
                           tuple(float(min(axis))-pad for axis in axes),
                           tuple(float(max(axis))+pad for axis in axes))


def _bind_independent_ready_return(settings,model,start,target):
    from app.control.cartesian_pvat_reference import MdhReferenceModel
    from app.digital_twin.docker_kinematics import nominal_forward_batch

    margin=settings.joint_limit_margin_rad
    lower=np.asarray(settings.soft_joint_min_rad)+margin
    upper=np.asarray(settings.soft_joint_max_rad)-margin
    tol=READY_RETURN_PATH_JOINT_TOLERANCE_RAD
    low,high=np.minimum(start,target)-tol,np.maximum(start,target)+tol
    if np.any(low<lower) or np.any(high>upper):
        raise ValueError('ready_return_independent_progress_outside_joint_limits')
    radii=MdhReferenceModel(model.tool,lower,upper).position_lipschitz
    tcp_low,tcp_high=np.asarray(settings.startup_tcp_min_m),np.asarray(settings.startup_tcp_max_m)
    remaining=np.array([[low,high]])
    certified_low,certified_high=np.full(3,np.inf),np.full(3,-np.inf)
    certified=0
    # A cell is accepted only if the model's maximum TCP displacement from
    # its center fits entirely inside the approved Cartesian box.
    for _ in range(48):
        centers=remaining.mean(axis=1)
        contributions=(remaining[:,1]-remaining[:,0])*.5*radii
        p=np.asarray([point for point,_ in nominal_forward_batch(centers,model.tool)])
        radius=contributions.sum(axis=1)[:,None]+READY_RETURN_PATH_TCP_PADDING_M
        inside=np.all(p-radius>=tcp_low,axis=1)&np.all(p+radius<=tcp_high,axis=1)
        if np.any(p<tcp_low) or np.any(p>tcp_high):
            break
        if inside.any():
            certified+=int(inside.sum())
            certified_low=np.minimum(certified_low,(p-radius)[inside].min(axis=0))
            certified_high=np.maximum(certified_high,(p+radius)[inside].max(axis=0))
        outside=remaining[~inside]
        if not len(outside):
            return ReadyReturnPath(start,target,model.model_sha256,tuple(map(float,certified_low)),
                                   tuple(map(float,certified_high)),certified)
        if len(outside)>8192:
            break
        axes=np.argmax(contributions[~inside],axis=1)
        indices=np.arange(len(outside))
        midpoint=centers[~inside][indices,axes]
        left,right=outside.copy(),outside.copy()
        left[indices,1,axes]=right[indices,0,axes]=midpoint
        remaining=np.concatenate((left,right))
    raise ValueError('ready_return_independent_progress_outside_workspace')


class RealTowardJSweepSession(GraspTrackingSession):
    """The shared latest-target loop with an admitted on-site native writer."""

    motion_diagnostic_kind = 'real_sweep_towardj_target'
    towardj_reply_timeout_s = REAL_SWEEP_TOWARDJ_REPLY_TIMEOUT_S
    # OwnedMotionCalls has the authoritative deadline for this SDK result.
    mailbox_reply_timeout_ns = None
    feedback_lead_ns = SWEEP_FEEDBACK_LEAD_NS

    def __init__(self, adapter, binding, *, heartbeat, **kwargs):
        from app.robots.finite_position_web import RealFinitePositionAdapter

        if type(adapter) is not RealFinitePositionAdapter or not adapter.position_real_continuous_sweep:
            raise ValueError('position_towardj_requires_real_scope')
        self.heartbeat = heartbeat
        self.headset_session = None
        self.short_input_gap = False
        self.boundary_pause = False
        self._wrist_anchor = None
        self._grasp_switch_feedback = None
        super().__init__(adapter, binding, **kwargs)
        if adapter.position_real_grasp_controls:
            # The saved ready pose is unchanged. Adopt its actual roll until
            # the operator selects a preset or commands a wrist turn.
            _,ready_q = adapter.position_model.forward(adapter.settings.teleop_ready_q)
            self.tool_roll = self.wrist_roll(self.center,ready_q)

    def _configure_workspaces(self, ready_q):
        settings = self.adapter.settings
        self.orientations = {'side': ready_q}
        workspace = make_real_sweep_workspace(settings, self.center)
        self.workspaces = {'side': workspace}
        if self.adapter.position_real_grasp_controls:
            self.orientations['side'],self.orientations['top'] = grasp_orientations(ready_q)
            self.workspaces['top'] = workspace
        adapter = self.adapter
        self.configure_sweep(adapter.position_arm_sweep_acceleration, adapter.position_arm_sweep_scale,
                             adapter.position_arm_sweep_joint_speed)

    def configure_sweep(self, acceleration, scale, joint_speed):
        if (acceleration not in self.adapter.sweep_accelerations or scale not in SWEEP_MOTION_SCALES
                or joint_speed not in self.adapter.sweep_joint_speeds):
            raise ValueError('position_sweep_settings_outside_site_limits')
        self.sweep_acceleration = acceleration
        self.sweep_joint_speed = joint_speed
        self.sweep_scale = scale
        self.sweep_acceleration_monitor = DockerSweepAccelerationMonitor(
            self.adapter.settings.control.max_joint_acceleration_radps2, numeric_epsilon=1e-9)

    def _check_feedback_rates(self, sample):
        self.adapter._position_feedback_limits(sample, acceleration_monitor=self.sweep_acceleration_monitor,
            joint_speed_limit=self.adapter.settings.control.max_joint_speed_radps)

    def start_is_quiet(self, sample):
        from app.robots.finite_position_web import BOUND_READY_REST_SPEED_RADPS

        return (sample.robot_state is BackendState.IDLE and sample.running_motion is None
                and sample.motion_state in (None,'FINISHED') and sample.estop is None
                and all(abs(v)<=BOUND_READY_REST_SPEED_RADPS
                        for rates in (sample.actual_qd,sample.target_qd) for v in rates))

    def _headset_age(self):
        received = self.heartbeat()
        if (received is None
                or not received.frame.session_id.startswith('quest-')
                or received.frame.visibility != 'visible' or not received.frame.tracking_valid
                or self.headset_session not in (None, received.frame.session_id)):
            raise ValueError('position_headset_input_unavailable')
        return received.frame.session_id, self.clock()-received.received_ns

    def _headset(self):
        session, age = self._headset_age()
        if not 0 <= age < INPUT_NS:
            raise ValueError('position_headset_input_unavailable')
        return session

    def check(self):
        super().check()
        if self.phase == 'fault':
            raise ValueError(self.reason or 'grasp_authority_revoked')
        if self.short_input_gap:
            raise ValueError('position_input_expired')
        active = self.gate.latest
        if active is not None and active.kind == 'held':
            if active.grasp_pose is not None:
                # The stick is an edge, unlike held Grip and Trigger. Keep the
                # same headset heartbeat live throughout planning and arrival.
                self._headset()
                return
            _, headset_age = self._headset_age()
            age = self.clock()-active.received_ns
            if 0 <= age < INPUT_NS and 0 <= headset_age < INPUT_NS:
                return
            self.tracking = False
            if not (0 <= age < SWEEP_SHORT_GAP_NS and 0 <= headset_age < SWEEP_SHORT_GAP_NS):
                raise ValueError('position_headset_input_unavailable')
            self.adapter._schedule_sdk_diagnostic(dict(kind='real_sweep_continuous_input_gap',
                generation=self.binding.generation, input_seq=active.seq, input_age_ms=age/1e6,
                headset_age_ms=headset_age/1e6, entered_steps=self.steps))
            if self.adapter.position_busy:
                self.short_input_gap = True
                raise ValueError('position_input_expired')
            self.require_gap_release(self.headset_session)
            self.gate.latest = None
        elif self.headset_session is not None and self.phase != 'hold':
            self._headset()

    def require_gap_release(self, headset: str, *, reason='position_input_expired') -> None:
        self.headset_session = headset
        self.phase = 'hold'
        self.reason = reason

    def near_box_excursion(self, sample):
        if (sample is None or not 0 <= self.clock()-sample.captured_ns < INPUT_NS
                or self.adapter._motion_boundary_fault(sample, workspace_contains=lambda _: True)
                or not self.adapter._joints_inside_limits(sample.target_q)):
            return False
        workspace = self.workspaces[self.grasp_pose]
        point = sample.actual_tcp.p
        excursion = tcp_box_excursion_m(point, workspace.lower, workspace.upper)
        return (0 < excursion <= SWEEP_EDGE_PAUSE_MAX_M
                and workspace.sector.contains_feedback(workspace.inverse_frame.apply(point)))

    async def run(self, intent):
        await super().run(intent)
        sample = self.adapter._snapshot
        if (self.phase == 'fault' and self.reason == 'position_tcp_outside_startup_envelope'
                and not self.closed and intent.sweep is not None and not intent.spin
                and sample is not None and sample.raw_running_motion in self.owned
                and self.near_box_excursion(sample)):
            try:
                self._headset()
                self.adapter._position_feedback_limits(sample,
                    acceleration_monitor=self.sweep_acceleration_monitor,
                    joint_speed_limit=self.adapter.settings.control.max_joint_speed_radps,
                    workspace_contains=lambda _: True)
            except ValueError as exc:
                self.reason = str(exc)
                return
            # The original sample was rejected. Never use it to plan or write
            # another target. A confirmed stop decides whether Grip can rearm.
            self.boundary_pause = True
            self.reason = 'grasp_workspace_limit'
            self.adapter._schedule_sdk_diagnostic(dict(kind='real_sweep_boundary_pause',
                generation=self.binding.generation, motion_id=sample.raw_running_motion))

    def inherit_grasp_after_verified_stop(self, previous, *, boundary=False):
        if not self.adapter.position_real_grasp_controls and not boundary:
            return
        sample = self.adapter._snapshot
        # Called only after the stop transaction has confirmed rest. An AR60
        # heartbeat gap must meet the same entry check as a fresh Grip, even
        # when the controller reports one residual encoder tick at rest.
        gap = not boundary and getattr(self.adapter, 'ar60_enabled', False) is True
        quiet = self.start_is_quiet if boundary or gap else self.quiet
        if sample is None or not quiet(sample) or sample.estop is not None:
            raise ValueError('grasp_recovery_motion_unverified')
        if gap and (self.adapter._motion_boundary_fault(sample)
                    or not self.adapter._joints_inside_limits(sample.target_q)):
            raise ValueError('grasp_recovery_geometry_unverified')
        if not 0 <= self.clock()-sample.captured_ns < INPUT_NS:
            raise ValueError('grasp_recovery_sample_stale')
        self.grasp_pose = previous.grasp_pose
        self.tool_roll = previous.tool_roll
        point, orientation = sample.actual_tcp.p, sample.actual_tcp.q
        roll = self.wrist_roll(point,orientation)
        if (not self.workspaces[self.grasp_pose].contains_feedback(point)
                or angle(orientation,self.orientation_at(self.grasp_pose,point,roll=roll))>ARRIVAL_RAD):
            raise ValueError('grasp_recovery_pose_unverified')
        self.tool_roll = roll
        if boundary or gap:
            self._check_sweep_geometry(sample)

    def offer(self, intent):
        features = self.adapter.position_real_grasp_controls
        if (intent.hand_pose is not None or ((intent.grasp_pose is not None or intent.spin) and not features)
                or (intent.kind == 'held' and intent.sweep is None and intent.grasp_pose is None)):
            raise ValueError('position_sweep_requires_grip')
        headset = self._headset() if intent.kind == 'held' or self.phase == 'hold' else None
        if intent.grasp_pose is not None and not self._tool_controls_neutral():
            raise ValueError('grasp_switch_requires_release')
        if intent.spin and not self._trigger_held():
            raise ValueError('position_spin_requires_trigger')
        was_released = self.gate.released
        super().offer(intent)
        if was_released:
            self._wrist_anchor = None
        if headset is not None:
            self.headset_session = headset

    async def snapshot(self, *, following=False):
        snapshot = await super().snapshot(following=following)
        self._check_sweep_geometry(snapshot)
        return snapshot

    def _check_sweep_geometry(self, snapshot):
        for joints, feedback in ((snapshot.actual_q, snapshot.actual_tcp),
                                (snapshot.target_q, snapshot.target_tcp)):
            p, q = self.adapter.position_model.forward(joints)
            if not self.workspaces[self.grasp_pose].contains_feedback(feedback.p):
                raise ValueError('grasp_workspace')
            if math.dist(p, feedback.p) > .0005 or angle(q, feedback.q) > math.radians(.25):
                raise ValueError('position_sweep_model_feedback_mismatch')
            self._check_grasp_switch_feedback(joints,feedback.q)

    def _check_grasp_switch_feedback(self,joints,orientation):
        if self._grasp_switch_feedback is None:
            return
        initial,arc,path = self._grasp_switch_feedback
        relative = (initial.inv()*Rotation.from_quat(orientation)).as_rotvec()
        fraction = float(np.clip(np.dot(relative,arc)/np.dot(arc,arc),0.,1.))
        expected = initial*Rotation.from_rotvec(arc*fraction)
        index = fraction*(len(path)-1)
        lo,hi = math.floor(index),math.ceil(index)
        close_branch = min(max(abs(a-b) for a,b in zip(joints,path[i],strict=True)) for i in (lo,hi))<=.10
        if (angle(orientation,expected.as_quat()) > ARRIVAL_RAD or not close_branch
                or self.adapter._cartesian_singularity_guarded(joints)):
            raise ValueError('grasp_switch_feedback_left_validated_path')

    def _publish_follow_sample(self, sample):
        self.adapter._publish_sweep_display(self.binding, sample)

    def _release_has_stable_position_candidate(self, sample, goal_joints, distance):
        # The controller can report a small nonzero rate after our task finishes.
        # Require the matching goal and corroborate stillness with measured positions.
        return (self.start_is_quiet(sample)
                and self._settled_offset(sample, goal_joints, distance) is not None)

    async def _settle_snapshot(self, *, released_target):
        if not released_target or not self.gate.released:
            return await super()._settle_snapshot(released_target=released_target)
        # This path only observes the already accepted target. Ignore a known
        # response that is too old to establish stillness, within the existing
        # read deadline. A timed-out or unknown RPC still propagates.
        sample = await self.snapshot(following=True)
        if self.clock()-sample.captured_ns >= GRASP_SETTLING_MAX_AGE_NS:
            return None
        return sample

    def _settled_offset(self, sample, goal_joints, distance):
        if (not self.gate.released or sample.estop is not None or self.motion_id is None
                or sample.raw_running_motion != self.motion_id or sample.motion_state != 'FINISHED'
                or distance > SWEEP_SETTLED_OFFSET_M
                or max(abs(a-b) for a,b in zip(sample.target_q, goal_joints, strict=True)) > .00001):
            return None
        joint_error = max(abs(a-b) for a,b in zip(sample.actual_q, goal_joints, strict=True))
        if joint_error > SWEEP_SETTLED_JOINT_RAD:
            return None
        return dict(position_error_m=distance, joint_error_rad=joint_error)

    def _feedback_matches_entry(self, sample):
        latest = self.adapter._snapshot
        if latest is None:
            return False
        if latest.running_motion is not None and latest.running_motion not in self.owned:
            raise ValueError('grasp_foreign_motion')
        return self.adapter._position_same_inputs(sample, latest)

    def _motion_intent_current(self, planned_intent):
        latest = self.gate.latest
        return bool(latest is not None and latest.sweep == planned_intent.sweep
                    and latest.spin==planned_intent.spin and (not latest.spin or self._trigger_held()))

    def _trigger_held(self):
        received = self.heartbeat()
        return bool(received and not received.frame.right.grip and received.frame.right.trigger >= .65)

    def _tool_controls_neutral(self):
        received = self.heartbeat()
        return bool(received and not received.frame.right.grip and received.frame.right.trigger < .65)

    def wrist_command(self, workspace, sample):
        if self._wrist_anchor is None:
            self._wrist_anchor = sample.actual_tcp.p
        point = self._wrist_anchor
        roll = self.wrist_roll(sample.actual_tcp.p,sample.actual_tcp.q)+WRIST_LEAD_RAD
        goal = Pose(p=point,q=self.orientation_at(self.grasp_pose,point,roll=roll))
        try:
            joints = tuple(map(float,self.kinematics.inverse(goal,sample.actual_q,local_limit=.10)))
        except ValueError:
            return None
        model = self.adapter.position_model
        # The calibrated TCP may be eccentric to J6. Check the full
        # compensated joint path from both feedback positions.
        for start in (sample.actual_q,sample.target_q):
            if max(abs(x-y) for x,y in zip(start,joints,strict=True)) > .10:
                return None
            for q in np.linspace(start,joints,5):
                p, orientation = model.forward(q)
                if (not workspace.contains_feedback(p) or math.dist(p,point) > .0005
                        or not self.adapter._joints_inside_limits(q)
                        or self.adapter._cartesian_singularity_guarded(q)
                        or angle(orientation,self.orientation_at(self.grasp_pose,p,
                            roll=self.wrist_roll(p,orientation)))>ARRIVAL_RAD):
                    return None
        return goal,joints

    def grasp_switch_path(self, target, start):
        curve = Slerp([0,1],Rotation.from_quat([start.actual_tcp.q,target.q]))
        seed = start.actual_q
        path = []
        for rot in curve(np.linspace(0,1,25)[1:]):
            pose = Pose(p=target.p,q=rot.as_quat())
            seed = tuple(map(float,self.kinematics.inverse(pose,seed,local_limit=.35)))
            if self.adapter._cartesian_singularity_guarded(seed):
                raise ValueError('grasp_switch_singular_configuration')
            path.append((pose,seed))
        return path

    async def change_pose(self, intent, start):
        desired = intent.grasp_pose
        if desired == self.grasp_pose:
            return
        workspace = self.workspaces[desired]
        if (not workspace.contains_feedback(start.actual_tcp.p)
                or abs(workspace.heading(start.actual_tcp.p)) > math.radians(5)):
            self.reason = 'grasp_switch_return_to_side_zone'
            return
        a = self.adapter
        target = Pose(p=start.actual_tcp.p,q=self.orientation_at(desired,start.actual_tcp.p,roll=0.))
        try:
            path = await asyncio.to_thread(self.grasp_switch_path,target,start)
        except ValueError:
            self.reason = 'grasp_switch_unreachable'
            return
        if (any(not a._joints_inside_limits(joints) for _,joints in path)
                or any(not workspace.contains_feedback(pose.p) for pose,_ in path)):
            self.reason = 'grasp_switch_unreachable'
            return

        def live():
            return self.switch is intent and not self.gate.released and self._tool_controls_neutral()

        # Confirm the native branch at the midpoint and endpoint. Use the
        # immediately preceding model branch as the original SDK seed.
        for index in (len(path)//2-1,len(path)-1):
            self.check()
            if not live():
                self.reason = 'grasp_switch_cancelled'
                return
            pose, expected = path[index]
            seed = path[index-1][1]
            raw = await a._position_math('kinematics_inverse',
                lambda: a._client.kinematics_inverse(pose_to_lebai(pose),list(seed)),self.check)
            joints = joint_vector(raw,'grasp_switch_unreachable')
            p,q = a.position_model.forward(joints)
            if (not a._joints_inside_limits(joints) or a._cartesian_singularity_guarded(joints)
                    or max(abs(x-y) for x,y in zip(joints,expected,strict=True)) > .01
                    or math.dist(p,pose.p)>ARRIVAL_M or angle(q,pose.q)>ARRIVAL_RAD):
                self.reason = 'grasp_switch_unreachable'
                return
        owner = a._hold_page_reads()
        try:
            sample = await self.snapshot()
            if (not self.quiet(sample) or math.dist(sample.actual_tcp.p,target.p) > .0001
                    or angle(sample.actual_tcp.q,start.actual_tcp.q) > .001
                    or max(abs(x-y) for x,y in zip(sample.actual_q,start.actual_q,strict=True))>.001):
                self.reason = 'grasp_switch_start_changed'
                return
            motion_id = await self.send('movel',target,sample,live)
            if motion_id is None:
                self.reason = 'grasp_switch_cancelled' if not live() else 'grasp_switch_feedback_expired'
                return
            a._schedule_sdk_diagnostic(dict(kind='real_grasp_pose_accepted',grasp_pose=desired,
                generation=self.binding.generation,input_seq=intent.seq,motion_id=motion_id))
        finally:
            a._release_page_reads(owner)
        initial = Rotation.from_quat(start.actual_tcp.q)
        arc = (initial.inv()*Rotation.from_quat(target.q)).as_rotvec()
        self._grasp_switch_feedback = (initial,arc,[start.actual_q,*(joints for _,joints in path)])
        try:
            await self.settle(target,timeout=20.,fixed_position=True)
        finally:
            self._grasp_switch_feedback = None
        self.grasp_pose = desired
        self.tool_roll = 0.

    async def _invoke_native(self, client, method, args, enter):
        if method!='towardj' and not (method=='movel' and self.adapter.position_real_grasp_controls):
            raise ValueError('position_sweep_towardj_only')

        def enter_target():
            if not enter():
                return False
            self.adapter._sweep_finished_task = None
            return True

        guarded = (client.native._position_guarded_towardj if method=='towardj'
                   else client.native._position_guarded_movel)
        return await guarded(args,enter_target)


class RealArmSweepSession(FinitePositionSession):
    """Keep one owned finite move, while following the latest held Grip input."""

    def __init__(self, adapter, binding, *, heartbeat, **kwargs):
        super().__init__(adapter, binding, **kwargs)
        self.heartbeat = heartbeat
        self.headset_session = None
        self.goal = None
        self.planned = None
        self._last_reported_gap_seq = None
        self._grip_gap_fault = False
        self._moving_samples = 0

    def _headset(self):
        received = self.heartbeat()
        if (received is None or not 0 <= self.clock()-received.received_ns < INPUT_NS
                or not received.frame.session_id.startswith('quest-')
                or received.frame.visibility != 'visible' or not received.frame.tracking_valid
                or self.headset_session not in (None, received.frame.session_id)):
            raise ValueError('position_headset_input_unavailable')
        return received.frame.session_id

    def _monitor(self):
        if self._grip_gap_fault:
            raise ValueError('position_input_expired')
        try:
            super()._monitor()
        except ValueError as error:
            if str(error) != 'position_input_expired':
                raise
            recovered = self._hold_for_grip_gap()
            self._record_grip_gap(recovered)
            if not recovered:
                # A late held packet can observe expiry before a control
                # tick. A following release cannot erase that fault.
                self._grip_gap_fault = True
                raise
            self._blocked_seq = self.gate.latest.seq
            # Invalidate the active plan's entry check before another packet
            # can make its input look fresh. Let any read RPC finish under its
            # own deadline and retain unknown-result handling.
            self.gate.latest = None
            self.goal = None
            self.phase = 'hold'
            self.reason = 'position_input_expired'
            self._rearm = False
            self._moving_samples = 0
        if self.headset_session is not None:
            self._headset()

    def _hold_for_grip_gap(self):
        if self.gate.entered_steps or self.adapter.position_planning_marker() is None:
            return False
        sample = self.adapter._snapshot
        if sample is None or sample.robot_state != BackendState.IDLE or sample.running_motion is not None:
            return False
        if any(rate != 0 for rates in (sample.actual_qd, sample.actual_qdd, sample.target_qd, sample.target_qdd)
                for rate in rates):
            return False
        try:
            self._headset()
        except ValueError:
            return False
        return True

    def _record_grip_gap(self, recovered):
        latest = self.gate.latest
        if latest.seq == self._last_reported_gap_seq:
            return
        self._last_reported_gap_seq = latest.seq
        frame = self.heartbeat()
        now = self.clock()
        self.adapter._schedule_sdk_diagnostic(dict(kind='real_sweep_grip_gap',
            input_seq=latest.seq, input_age_ms=(now-latest.received_ns)/1e6,
            headset_seq=frame.frame.seq if frame else None,
            headset_age_ms=(now-frame.received_ns)/1e6 if frame else None,
            headset_client_ms=frame.frame.client_mono_ms if frame else None,
            phase=self.phase, entered_steps=self.gate.entered_steps,
            outcome='hold_requires_release' if recovered else 'fault'))

    def offer(self, intent):
        if self.closed or self.phase == 'fault':
            raise ValueError('position_session_closed')
        if self._grip_gap_fault:
            raise ValueError('position_input_expired')
        if (not intent.session_id.startswith('xr-finite-')
                or intent.kind == 'held' and (intent.sweep is None or intent.spin)):
            raise ValueError('position_sweep_requires_grip')
        if intent.kind == 'held':
            latest = self.gate.latest
            if not self.gate.released and latest is not None and self.clock()-latest.received_ns >= INPUT_NS:
                self._monitor()
            if self.phase == 'hold' and self.reason == 'position_input_expired' and (not self._rearm or self.busy):
                raise ValueError('position_sweep_requires_release')
            if self.gate.released and (self.busy or any(intent.sweep)):
                raise ValueError('position_sweep_requires_neutral_grip')
        headset = self._headset() if intent.kind == 'held' else None
        super().offer(intent)
        if headset is not None:
            self.headset_session = headset
        if intent.kind == 'release':
            self.goal = None
            self._moving_samples = 0
        else:
            self._moving_samples = self._moving_samples+1 if any(intent.sweep) else 0
            if self.goal is not None:
                self.goal.offer(intent.sweep)

    def _ready_for_step(self):
        latest = self.gate.latest
        if self.gate.released or latest is None or latest.sweep is None:
            return False
        if self.gate.entered_steps:
            self.phase = 'hold'
            self.reason = 'position_sweep_step_complete'
            return False
        if self.goal is None:
            # The first nonzero sample can precede the intended direction
            # by a frame. Start from the latest of two live moving samples.
            return self._moving_samples >= 2
        # Observation here only avoids planning stationary input. The
        # finite adapter performs a new read and the full native-entry audit.
        sample = self.adapter._snapshot
        return sample is None or math.dist(sample.actual_tcp.p, self.goal.position) >= .0015

    def _require_entry(self, intent):
        super()._require_entry(intent)
        if self.planned is None:
            return
        goal, start, target = self.planned
        if self.goal is not goal:
            raise ValueError('position_entry_revoked')
        step = tuple(b-a for a, b in zip(start, target, strict=True))
        remaining = tuple(b-a for a, b in zip(start, goal.position, strict=True))
        length = math.hypot(*step)
        along = sum(a*b for a, b in zip(step, remaining, strict=True))/length
        if along < length-.00025 or along < .85*math.hypot(*remaining):
            raise ValueError('position_entry_revoked')

    async def _plan_step(self, intent, *, authorize):
        self.planned = None

        def target_builder(sample):
            settings = self.adapter.settings
            if self.goal is None:
                ready, _ = self.adapter.position_model.forward(settings.teleop_ready_q)
                self.goal = ArmSweepGoal(sample.tcp_p, sample.tcp_q, settings.teleop_ready_q[0],
                    settings.startup_tcp_min_m, settings.startup_tcp_max_m, ready=ready)
                self.goal.offer(self.gate.latest.sweep)
            target, orientation = self.goal.step(sample.tcp_p, self.adapter.position_step_m)
            self.planned = self.goal, sample.tcp_p, target
            return target, orientation

        return await self.adapter.plan_step(intent, authorize=authorize, target_builder=target_builder)
