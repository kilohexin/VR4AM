import asyncio
import math
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
import numpy as np
from pydantic import ValidationError
from scipy.spatial.transform import Rotation, Slerp

from app.control.cartesian_pvat_reference import MdhReferenceModel
from app.control.docker_grasp_session import (
    ArmSweepWorkspace, DockerGraspSession, SideGraspWorkspace, TopGraspWorkspace,
    grasp_orientations, limit_translation_lead,
)
from app.commissioning.finite_position_site import MdhPositionModel
from app.digital_twin.docker_runtime import docker_settings
from app.schemas.messages import FinitePositionInputMessage, Pose


def test_sweep_configuration_applies_selected_acceleration_and_scale():
    session = DockerGraspSession.__new__(DockerGraspSession)
    session.adapter = SimpleNamespace(_docker_admission={"port": 3030}, _docker_test_container=None)
    session.configure_sweep(.17, 2.)
    assert session.sweep_acceleration == .17
    assert session.sweep_scale == 2.
    assert session.sweep_acceleration_monitor.limit == .17
    assert session.sweep_acceleration_monitor.instant_limit == .17
    with pytest.raises(ValueError, match="grasp_invalid_sweep_settings"):
        session.configure_sweep(.17, True)
    with pytest.raises(ValueError, match="grasp_acceleration_requires_isolated_docker"):
        session.configure_sweep(.30, 1.)
    with pytest.raises(ValueError, match="grasp_speed_requires_isolated_docker"):
        session.configure_sweep(.20, 1., 1.5)
    assert session.sweep_scale == 2.
    session.adapter._docker_admission = {"port": 13030}
    session.adapter._docker_test_container = "isolated"
    for acceleration in (.23, .30, .60):
        session.configure_sweep(acceleration, 1.3)
        assert session.sweep_acceleration == acceleration
        assert session.sweep_scale == 1.3
        assert session.sweep_acceleration_monitor.limit == acceleration
        assert session.sweep_acceleration_monitor.instant_limit == acceleration
    session.configure_sweep(5., 1., 1.5)
    assert session.sweep_joint_speed == 1.5
    assert session.sweep_acceleration_monitor.limit == 5.
    session.configure_sweep(5., 1., 3.14)
    assert session.sweep_joint_speed == 3.14
    with pytest.raises(ValueError, match="grasp_invalid_sweep_settings"):
        session.configure_sweep(5., 1., 3.1)
    session.configure_sweep(.20, 1.)
    assert session.sweep_acceleration_monitor is None


@pytest.mark.parametrize(("acceleration", "lead"), [(.30, .020), (.45, .017), (.60, .014), (5., .014), (9.42, .014)])
def test_sweep_target_lead_accounts_for_faster_grip_release(acceleration, lead):
    session = object.__new__(DockerGraspSession)
    session.sweep_acceleration = acceleration
    session.grasp_pose = "side"
    orientation = (0., 0., 0., 1.)
    session.orientation_at = lambda *args: orientation
    session.goal_joints = lambda *args: (0.,)*6
    center = (-.38484, -.12063, .21128)
    workspace = ArmSweepWorkspace(center)
    sample = SimpleNamespace(actual_tcp=Pose(p=center, q=orientation))
    position = workspace.advance(center, (0.,)*3, (0., 0., .1))
    goal, _ = session.next_command(workspace, position, orientation, sample)
    assert math.dist(goal.p, center) == pytest.approx(lead)


@pytest.mark.parametrize(("sweep", "lead"), [
    ((.5, 0., 0.), .018),
    ((0., .04, 0.), .014),
    ((0., 0., .04), .014),
])
def test_larger_sweep_lead_only_increases_sideways_travel(sweep, lead):
    session = object.__new__(DockerGraspSession)
    session.sweep_acceleration = 5.
    session.adapter = SimpleNamespace(position_arm_sweep_sideways_lead_mm=18)
    session.grasp_pose = "side"
    orientation = (0., 0., 0., 1.)
    session.orientation_at = lambda *args: orientation
    session.goal_joints = lambda *args: (0.,)*6
    center = (-.38484, -.12063, .21128)
    workspace = ArmSweepWorkspace(center)
    sample = SimpleNamespace(actual_tcp=Pose(p=center, q=orientation))
    position = workspace.advance(center, (0.,)*3, sweep)
    goal, _ = session.next_command(workspace, position, orientation, sample)
    assert math.dist(goal.p, center) == pytest.approx(lead, abs=2e-6)


@pytest.mark.parametrize("proposed,intent,allow_fine,expected", [
    ((.0005, 0., 0.), (.0006, 0., 0.), True, True),
    ((.0005, 0., 0.), (.0006, 0., 0.), False, False),
    ((.0005, 0., 0.), (.0002, 0., 0.), True, False),
    ((.0005, 0., 0.), (0., 0., 0.), True, False),
    ((.0005, 0., 0.), (-.0006, 0., 0.), True, False),
    ((.0005, 0., 0.), (0., .0006, 0.), True, False),
    ((.0002, 0., 0.), (.0006, 0., 0.), True, False),
    ((.0009, 0., 0.), (0., 0., 0.), True, True),
])
def test_fine_sweep_target_requires_matching_hand_progress(proposed, intent, allow_fine, expected):
    origin = (0., 0., 0.)
    session = object.__new__(DockerGraspSession)
    assert session._sweep_target_changed(proposed, origin, intent, origin, allow_fine=allow_fine) is expected


async def test_fine_sweep_keeps_the_last_accepted_intent_after_a_skipped_entry(monkeypatch):
    session = object.__new__(DockerGraspSession)
    origin = Pose(p=(-.38484, -.12063, .21128), q=(0., 0., 0., 1.))
    session.grasp_pose = "side"
    session.orientations = {"side": origin.q}
    session.workspaces = {"side": ArmSweepWorkspace(origin.p)}
    session.orientation_at = lambda *_: origin.q
    session.feedback_lead_ns = 25_000_000
    session.sweep_acceleration = .60
    session.sweep_scale = 1.
    session.motion_id = None
    session.binding = SimpleNamespace(generation=1)
    session.adapter = SimpleNamespace(position_arm_sweep_aligned_feedback=True,
        _hold_page_reads=object, _release_page_reads=lambda _: None)
    now = 300_000_000
    session.clock = lambda: now
    initial = SimpleNamespace(session_id="xr-finite-test", generation=1, seq=1,
                              spin=0, received_ns=now, sweep=(0., 0., .05))
    session.gate = SimpleNamespace(released=False, latest=initial)
    sent = []
    read_count = 0

    async def sleep(seconds):
        nonlocal now
        now += round(seconds*1e9)

    async def snapshot(*, following):
        nonlocal read_count
        read_count += 1
        assert read_count <= 4
        session.gate.latest = SimpleNamespace(session_id=initial.session_id, generation=1,
            seq=read_count+1, spin=0, received_ns=now, sweep=(0., 0., .0505))
        if read_count == 4:
            session.tracking = False
            session.gate.released = True
        offset = .0005 if read_count <= 2 else .001
        return SimpleNamespace(actual_tcp=Pose(p=(*origin.p[:2], origin.p[2]+offset), q=origin.q),
                               captured_ns=now)

    def command(workspace, goal, orientation, sample):
        return Pose(p=workspace.next_target(goal, sample.actual_tcp.p, .014), q=orientation), (0.,)*6

    async def send(method, goal, sample, live, *, joints, timing):
        assert live()
        sent.append((timing["input_seq"], timing["target_delta_m"]))
        if timing["input_seq"] == 2:
            timing["native_entry_skipped"] = "feedback_changed_before_sdk"
            return None
        return len(sent)

    session.snapshot = snapshot
    session.next_command = command
    session.send = send
    monkeypatch.setattr("app.control.docker_grasp_session.asyncio.sleep", sleep)
    await session.follow(initial, SimpleNamespace(actual_tcp=origin, captured_ns=now))
    assert [seq for seq, _ in sent] == [1, 2, 3]
    assert [delta for _, delta in sent] == pytest.approx([.014, .0005, .0005])


@pytest.mark.asyncio
@pytest.mark.parametrize("release_during_wait", [False, True])
@pytest.mark.parametrize("feedback_lead_ns", [None, 25_000_000])
async def test_sweep_preserves_fresh_feedback_for_upcoming_dispatch(monkeypatch, release_during_wait, feedback_lead_ns):
    session = object.__new__(DockerGraspSession)
    session.feedback_lead_ns = feedback_lead_ns
    start_pose = Pose(p=(-.38484, -.12063, .21128), q=(0., 0., 0., 1.))
    session.grasp_pose = "side"
    session.orientations = {"side": start_pose.q}
    session.workspaces = {"side": ArmSweepWorkspace(start_pose.p)}
    session.orientation_at = lambda *args: start_pose.q
    session.adapter = SimpleNamespace(
        position_arm_sweep_aligned_feedback=True, _hold_page_reads=object,
        _release_page_reads=lambda owner: None,
    )
    session.check = lambda: None
    session.binding = SimpleNamespace(generation=2)
    session.motion_id = None
    session.sweep_acceleration = .30
    session.sweep_scale = 1.
    now = 300_000_000
    session.clock = lambda: now
    initial = SimpleNamespace(session_id="xr-finite-test", generation=2, spin=0, seq=1,
                              received_ns=now, sweep=(.1, 0., 0.))
    session.gate = SimpleNamespace(released=False, latest=initial)
    start = SimpleNamespace(actual_tcp=start_pose, captured_ns=now)
    emitted = []
    read_starts = []
    async def sleep(seconds):
        nonlocal now
        now += round(seconds*1e9)
        if release_during_wait and seconds > .005:
            session.tracking = False
            session.gate.released = True

    async def snapshot(*, following):
        nonlocal now
        read_starts.append(now)
        assert len(read_starts) <= (2 if feedback_lead_ns else 1)
        now += 50_000_000 if feedback_lead_ns else 80_000_000 if len(read_starts)>1 else 40_000_000
        session.gate.latest = SimpleNamespace(
            session_id=initial.session_id, generation=2, spin=0, seq=len(read_starts)+1,
            received_ns=now, sweep=(.12+.04*len(read_starts), 0., 0.),
        )
        # The first accepted target made progress before the second command.
        return SimpleNamespace(actual_tcp=Pose(p=(-.381, -.132-.011*(len(read_starts)-1), .21128), q=start_pose.q),
                               captured_ns=read_starts[-1])

    async def send(method, goal, sample, live, **kwargs):
        nonlocal now
        emitted.append(now)
        assert live()
        assert now-sample.captured_ns < 100_000_000
        if len(emitted)==(3 if feedback_lead_ns else 2):
            session.tracking = False
        else:
            now += 40_000_000 if len(emitted)==1 else 10_000_000
        return len(emitted)

    session.snapshot = snapshot
    session.send = send
    session.next_command = lambda workspace, goal, orientation, sample: (
        Pose(p=workspace.next_target(goal, sample.actual_tcp.p), q=start_pose.q), (0.,)*6,
    )
    monkeypatch.setattr("app.control.docker_grasp_session.asyncio.sleep", sleep)
    await session.follow(initial, start)
    if feedback_lead_ns:
        assert read_starts == ([] if release_during_wait else [375_000_000, 470_000_000])
        assert emitted == ([300_000_000] if release_during_wait else [300_000_000, 425_000_000, 525_000_000])
    else:
        assert len(read_starts) == 1
        assert emitted == ([300_000_000] if release_during_wait else [300_000_000, 400_000_000])


@pytest.mark.asyncio
@pytest.mark.parametrize("skip_reason", ["feedback_expired_before_sdk", "input_or_release_before_sdk"])
async def test_sweep_unentered_target_does_not_consume_the_next_slot(monkeypatch, skip_reason):
    session = object.__new__(DockerGraspSession)
    pose = Pose(p=(-.38484, -.12063, .21128), q=(0., 0., 0., 1.))
    workspace = ArmSweepWorkspace(pose.p)
    session.grasp_pose = "side"
    session.orientations = {"side": pose.q}
    session.workspaces = {"side": workspace}
    session.orientation_at = lambda *args: pose.q
    session.adapter = SimpleNamespace(
        position_arm_sweep_aligned_feedback=True, _hold_page_reads=object,
        _release_page_reads=lambda owner: None,
    )
    session.binding = SimpleNamespace(generation=2)
    session.motion_id = None
    session.sweep_acceleration = .60
    session.sweep_scale = 1.
    now = 300_000_000
    session.clock = lambda: now
    initial = SimpleNamespace(session_id="xr-finite-test", generation=2, spin=0, seq=1,
                              received_ns=now, sweep=(.12, 0., 0.))
    session.gate = SimpleNamespace(released=False, latest=initial)
    initial_feedback = SimpleNamespace(actual_tcp=pose, captured_ns=now)
    reads = 0
    emitted, skipped = [], []

    async def sleep(seconds):
        nonlocal now
        now += round(seconds*1e9)

    async def snapshot(*, following):
        nonlocal now, reads
        reads += 1
        captured = now
        now += 40_000_000 if reads==1 else 20_000_000
        session.gate.latest = SimpleNamespace(
            session_id=initial.session_id, generation=2, spin=0, seq=reads+1,
            received_ns=now, sweep=(.16, 0., 0.),
        )
        tcp = Pose(p=workspace.advance(pose.p, (0.,)*3, (.03, 0., 0.)), q=pose.q)
        return SimpleNamespace(actual_tcp=tcp, captured_ns=captured)

    def plan(region, goal, orientation, sample):
        nonlocal now
        if reads==1:
            now += 55_000_000
        return Pose(p=region.next_target(goal, sample.actual_tcp.p, .014), q=pose.q), (0.,)*6

    async def send(method, goal, sample, live, *, joints, timing):
        nonlocal now
        assert live()
        if now-sample.captured_ns >= 100_000_000:
            timing["native_entry_skipped"] = skip_reason
            if skip_reason == "input_or_release_before_sdk":
                session.gate.latest = SimpleNamespace(
                    session_id=initial.session_id, generation=2, spin=0, seq=3,
                    received_ns=now, sweep=(.18, 0., 0.),
                )
            skipped.append(timing["input_seq"])
            return None
        emitted.append((now, timing["input_seq"], timing["blocks_after_previous_target"]))
        if len(emitted)==1:
            now += 40_000_000
        else:
            session.tracking = False
        return len(emitted)

    session.snapshot = snapshot
    session.next_command = plan
    session.send = send
    monkeypatch.setattr("app.control.docker_grasp_session.asyncio.sleep", sleep)
    await session.follow(initial, initial_feedback)
    assert skipped == [2]
    assert emitted == [(300_000_000, 1, {}), (480_000_000, 3, {skip_reason: 1})]


def test_batched_nominal_forward_matches_scalar_samples_with_tool_offset():
    from app.commissioning.native_jog_mdh import MdhTool
    from app.digital_twin.docker_kinematics import nominal_forward_batch

    tool = MdhTool((.023, -.014, .209), tuple(map(float, Rotation.from_euler("x", .2).as_quat())))
    model = MdhPositionModel(tool)
    q = np.random.default_rng(42).uniform(-2.5, 2.5, (30, 6))
    batch = list(nominal_forward_batch(q, tool))
    assert len(batch) == len(q)
    for (position, orientation), joints in zip(batch, q, strict=True):
        expected_p, expected_q = model.forward(joints)
        assert position == pytest.approx(expected_p, abs=1e-12)
        difference = Rotation.from_quat(orientation).inv()*Rotation.from_quat(expected_q)
        assert difference.magnitude() < 1e-12


def test_presets_point_horizontally_and_down_with_lateral_jaw_opening():
    original = Rotation.from_matrix([[0, 0, -1], [-1, 0, 0], [0, 1, 0]]).as_quat()
    side, down = grasp_orientations(original)
    assert Rotation.from_quat(side).apply([0, 0, 1]) == pytest.approx([-1, 0, 0])
    assert Rotation.from_quat(down).apply([0, 0, 1]) == pytest.approx([0, 0, -1])
    for pose in (side, down):
        assert Rotation.from_quat(pose).apply([0, 1, 0]) == pytest.approx([0, -1, 0])


def test_arm_sweep_center_matches_ready_and_covers_both_quadrants_in_order():
    center = (-.38484, -.12063, .21128)
    region = ArmSweepWorkspace(center)
    zero = (0., 0., 0.)
    left, middle, right = [region.advance(center, zero, (a, 0., 0.)) for a in (math.pi/2, 0., -math.pi/2)]
    assert middle == pytest.approx(center)
    assert left == pytest.approx((-center[1], center[0], center[2]))
    assert right == pytest.approx((center[1], -center[0], center[2]))
    assert region.contains_feedback(left) and region.contains_feedback(right)
    p = left
    for _ in range(150):
        following = region.next_target(right, p)
        assert region.contains_feedback(following)
        assert math.dist(p, following) <= .012+1e-9
        p = following
    assert p == pytest.approx(right)


def test_arm_sweep_slides_at_angle_limit_and_retreats_after_overshoot():
    center = (-.38484, -.12063, .21128)
    region = ArmSweepWorkspace(center)
    zero = (0., 0., 0.)
    outside = (2.2, .02, .02)
    edge = region.advance(center, zero, outside)
    assert region.heading(edge) == pytest.approx(math.pi/2)
    assert math.hypot(*edge[:2]) == pytest.approx(math.hypot(*center[:2])+.02)
    assert edge[2] == pytest.approx(center[2]+.02)
    slid = region.advance(edge, outside, (2.4, .03, .035))
    assert region.heading(slid) == pytest.approx(math.pi/2)
    assert slid[2] == pytest.approx(center[2]+.035)
    retreat = region.advance(slid, (2.4, .03, .035), (2.3, .03, .035))
    assert region.heading(retreat) == pytest.approx(math.pi/2-.1)
    assert region.advance(retreat, zero, zero) == pytest.approx(retreat)


def test_arm_sweep_extension_preserves_tool_offset_in_the_joint_one_frame():
    center = (-.38484, -.12063, .21128)
    region = ArmSweepWorkspace(center)
    turn = math.pi/2
    extended = region.advance(center, (0.,)*3, (turn, .04, .025))
    unrotated = Rotation.from_rotvec([0., 0., -turn]).apply(extended)
    assert unrotated[1] == pytest.approx(center[1])
    assert region.heading(extended) == pytest.approx(turn)
    assert math.hypot(*unrotated[:2]) == pytest.approx(math.hypot(*center[:2])+.04)


def test_arm_sweep_lead_accounts_for_offset_when_sliding_along_edge():
    region = ArmSweepWorkspace((-.38484, -.12063, .21128))
    for start in (region.inner, region.outer):
        actual = region.point(math.pi/2, start, region.low)
        other_edge = region.outer if start == region.inner else region.inner
        for turn in (math.pi/2, 0., -math.pi/2):
            goal = region.point(turn, other_edge, region.high)
            p = region.next_target(goal, actual, .012)
            assert region.contains_feedback(p)
            assert .005 < math.dist(actual, p) <= .012+1e-9


def test_wider_sweep_keeps_extension_and_height_independent_until_top_reach_limit():
    center = (-.38484, -.12063, .21128)
    radius = math.hypot(*center[:2])
    zero = (0.,)*3
    side = ArmSweepWorkspace(center)
    top = ArmSweepWorkspace(center, top=True)
    for region in (side, top):
        lifted = region.advance(center, zero, (0., -.12, .12))
        assert math.hypot(*lifted[:2]) == pytest.approx(radius-.12)
        assert lifted[2] == pytest.approx(center[2]+.12)
    extended = top.advance(center, zero, (0., .04, 0.))
    edge = top.advance(extended, zero, (0., 0., .13))
    assert math.hypot(*edge[:2]) == pytest.approx(radius+.04)
    assert edge[2] == pytest.approx(center[2]+.04)
    assert top.at_limit(edge)
    retreat = top.advance(edge, (0., 0., .13), (0., -.02, .12))
    assert math.hypot(*retreat[:2]) == pytest.approx(radius+.02)
    assert retreat[2] == pytest.approx(edge[2]-.01)


def test_sweep_protocol_rejects_absolute_field_and_requires_a_zero_at_grip_start():
    base = dict(v=1, type="finite_position_input", session_id="xr-finite-test",
                generation=1, seq=1, kind="held", vector=(0.,)*3)
    current = FinitePositionInputMessage(**base, relative_sweep=(math.pi,.06,-.07))
    with pytest.raises(ValidationError):
        FinitePositionInputMessage(**base, sweep=(math.pi/2,0.,0.))

    session = object.__new__(DockerGraspSession)
    session.check = lambda: None
    session.phase = "ready"
    session.grasp_pose = "side"
    session.workspaces = {"side": ArmSweepWorkspace((-.4, 0., .2))}
    session.switch = None
    session.grip_xyz = False
    session.gate = SimpleNamespace(released=True, offer=lambda intent: pytest.fail("Nonzero start"))
    intent = SimpleNamespace(**current.model_dump(), sweep=current.relative_sweep)
    with pytest.raises(ValueError, match="grasp_sweep_requires_zero"):
        session.offer(intent)

    session.worker = object()
    intent.sweep = (0.,)*3
    with pytest.raises(ValueError, match="grasp_wait_for_arrival"):
        session.offer(intent)


@pytest.mark.parametrize("grasp_pose", ["side", "top"])
def test_pure_sweep_changes_only_joint_one(grasp_pose):
    settings = docker_settings(fixed_grasp_vr=True).lebai
    model = MdhPositionModel.from_settings(settings)
    center, ready_orientation = model.forward(settings.teleop_ready_q)
    region = ArmSweepWorkspace(center)
    session = object.__new__(DockerGraspSession)
    session.adapter = SimpleNamespace(position_model=model)
    session.grasp_pose = grasp_pose
    session.tool_roll = 0.
    session.workspaces = {grasp_pose: region}
    session.orientations = dict(zip(("side", "top"), grasp_orientations(ready_orientation)))
    margin = settings.joint_limit_margin_rad
    solver = MdhReferenceModel(model.tool, np.add(settings.soft_joint_min_rad, margin),
                               np.subtract(settings.soft_joint_max_rad, margin))
    start = Pose(p=center, q=session.orientation_at(grasp_pose, center))
    q = tuple(solver.inverse(start, settings.teleop_ready_q))
    session.kinematics = SimpleNamespace(lower=solver.lower, upper=solver.upper,
        inverse=lambda *args, **kwargs: pytest.fail("Pure joint-one turn requires no IK"))
    sample = SimpleNamespace(actual_q=q, target_q=q, actual_tcp=start)
    p = region.advance(center, (0., 0., 0.), (.02, 0., 0.))
    goal = Pose(p=p, q=session.orientation_at(grasp_pose, p))
    assert session.goal_joints(region, goal, sample) == pytest.approx((q[0]+.02, *q[1:]))


def test_relative_sweep_allows_positive_wrist_spin_only():
    base = dict(v=1, type="finite_position_input", session_id="xr-finite-test",
                generation=1, seq=1, kind="held", vector=(0.,)*3, relative_sweep=(0.,)*3)
    assert FinitePositionInputMessage(**base, spin=1).spin == 1
    with pytest.raises(ValidationError):
        FinitePositionInputMessage(**base, spin=-1)
    with pytest.raises(ValidationError):
        FinitePositionInputMessage(**{**base, "relative_sweep": (.01,0.,0.)}, spin=1)


def test_wrist_spin_changes_only_joint_six_and_preserves_tool_axis():
    settings = docker_settings(fixed_grasp_vr=True).lebai
    model = MdhPositionModel.from_settings(settings)
    center, ready_orientation = model.forward(settings.teleop_ready_q)
    region = ArmSweepWorkspace(center)
    session = object.__new__(DockerGraspSession)
    session.adapter = SimpleNamespace(position_model=model)
    session.kinematics = SimpleNamespace(upper=settings.soft_joint_max_rad)
    session.grasp_pose = "side"
    session.tool_roll = 0.
    session.workspaces = {"side": region}
    session.orientations = {"side": grasp_orientations(ready_orientation)[0]}
    sample = SimpleNamespace(actual_q=settings.teleop_ready_q, target_q=settings.teleop_ready_q,
                             actual_tcp=Pose(p=center, q=ready_orientation))
    goal, joints = session.wrist_command(region, sample)
    assert joints[:5] == settings.teleop_ready_q[:5]
    assert math.dist(goal.p, center) < 1e-5
    roll = session.wrist_roll(goal.p, goal.q)-session.wrist_roll(center, ready_orientation)
    assert roll == pytest.approx(math.radians(2))
    assert Rotation.from_quat(goal.q).apply([0, 0, 1]) == pytest.approx(
        Rotation.from_quat(ready_orientation).apply([0, 0, 1]))


def test_prepare_in_side_grasp_with_lateral_jaw_opening():
    settings = docker_settings(fixed_grasp_vr=True).lebai
    _, ready_tcp = MdhPositionModel.from_settings(settings).forward(settings.teleop_ready_q)
    assert Rotation.from_quat(ready_tcp).apply([0, 1, 0]) == pytest.approx([0, -1, 0], abs=1e-4)


def test_target_translation_is_bounded_in_fixed_box_and_ahead_of_feedback():
    region = SideGraspWorkspace((0, 0, 0))
    goal = region.advance((0, 0, 0), (0, 0, 0), (10, 10, -10))
    p = limit_translation_lead(goal, (0, 0, 0))
    assert math.hypot(*p) == pytest.approx(.012)
    assert p == pytest.approx([.012 / math.sqrt(3)] * 3)
    p = limit_translation_lead(goal, (.054, .054, .054))
    assert p == pytest.approx([.05] * 3)


@pytest.mark.parametrize("hand", [(1, 1, -1), (-1, -1, 1)])
def test_grasp_commands_leave_room_for_controller_path_at_box_edges(hand):
    p = SideGraspWorkspace((0, 0, 0)).advance((0, 0, 0), (0, 0, 0), hand)
    assert tuple(abs(value) for value in p) == pytest.approx([.05] * 3)


def test_grasp_slides_along_edge_then_immediately_moves_inward():
    center = (0, 0, 0)
    region = SideGraspWorkspace(center)
    edge = region.advance(center, center, (0, .2, 0))
    slide = region.advance(edge, (0, .2, 0), (.01, .21, 0))
    inward = region.advance(slide, (.01, .21, 0), (.01, .205, 0))
    assert edge == pytest.approx([0, 0, .05])
    assert slide == pytest.approx([.01, 0, .05])
    assert inward == pytest.approx([.01, 0, .045])


def test_top_grasp_front_half_ring_clips_and_allows_boundary_motion():
    region = TopGraspWorkspace((-.385, -.121, .211))
    neutral = (0., 0., 0.)
    outer = region.advance((-.4, 0., .211), neutral, (-.2, .2, 0.))
    assert outer == pytest.approx((-region.outer, 0., region.high))
    slide = region.advance(outer, (-.2, .2, 0.), (-.21, .21, -.035))
    assert slide[1] > .03
    assert math.hypot(*slide[:2]) == pytest.approx(region.outer)
    inward = region.advance(slide, (-.21, .21, -.035), (-.20, .20, -.035))
    assert math.hypot(*inward[:2]) < region.outer - .005
    assert inward[2] == pytest.approx(region.high - .01)
    for sign in (-1, 1):
        edge = region.project((.1, sign * .4, .211), outer)
        assert edge == pytest.approx((0., sign * .4, .211))
        assert region.contains_feedback(edge)
    assert not region.contains_feedback((.03, .4, .211))
    assert not region.contains_feedback((-.25, 0., .211))


def test_side_grasp_covers_50_mm_in_each_direction_and_slowly_approaches_edges():
    region = SideGraspWorkspace((0., 0., 0.))
    edge = region.advance((0., 0., 0.), (0., 0., 0.), (.2, .2, -.2))
    assert edge == pytest.approx((.05, .05, .05))
    p = region.next_target(edge, (.053, .037, .045))
    assert max(p) <= .05
    assert math.dist(region.next_target(edge, (.045, .04, .04)), (.045, .04, .04)) < .009
    slide = region.advance(edge, (.2, .2, -.2), (.3, .19, -.3))
    assert slide == pytest.approx((.05, .05, .04))
    assert region.advance(slide, (.3, .19, -.3), (.29, .19, -.3)) == pytest.approx((.04, .05, .04))
    assert not region.contains_feedback((.06, 0., 0.))


def test_top_target_stays_in_command_region_when_feedback_is_in_inner_margin():
    region = TopGraspWorkspace((-.4, 0., .2))
    goal = (0., -region.inner, .2)
    r = region.inner-.005
    p = region.next_target(goal, (-r/2, r*math.sqrt(3)/2, .2), lead=.003)
    assert math.hypot(*p[:2]) == pytest.approx(region.inner)


def test_top_retreat_from_one_inner_edge_towards_the_other_follows_front_arc():
    region = TopGraspWorkspace((-.4, 0., .2))
    actual = (0., region.inner, .2)
    p = region.next_target((0., -region.inner, .2), actual)
    assert p[0] < -.01
    assert math.hypot(*p[:2]) == pytest.approx(region.inner)
    assert math.dist(p, actual) <= .012


def test_top_grasp_center_accepts_cartesian_translation_on_both_sides_of_old_ring():
    center = (-.38484, -.12063, .21128)
    region = TopGraspWorkspace(center)
    for base_goal in ((center[0], center[1]-.060, center[2]),
                      (center[0]+.030, center[1]+.060, center[2])):
        delta = np.subtract(base_goal, center)
        hand = (delta[0], delta[2], -delta[1])
        assert region.advance(center, (0., 0., 0.), hand) == pytest.approx(base_goal)
        assert region.contains_feedback(base_goal)
        assert not region.at_limit(base_goal)
        near = tuple(np.add(center, .3*delta))
        assert region.next_target(base_goal, near) == pytest.approx(limit_translation_lead(base_goal, near))


def test_top_cartesian_edge_does_not_pull_an_unavailable_direction_into_another_axis():
    center = (-.38484, -.12063, .21128)
    region = TopGraspWorkspace(center)
    point = (center[0]+.034, center[1], center[2])
    outward = region.advance(point, (0., 0., 0.), (.03, .004, -.005))
    assert outward == pytest.approx((point[0], point[1]+.005, point[2]+.004))
    inward = region.advance(outward, (.03, .004, -.005), (.025, .004, -.005))
    assert inward == pytest.approx((point[0]-.005, point[1]+.005, point[2]+.004))


def test_top_ring_entry_does_not_snap_to_box_face_for_submillimetre_overshoot():
    center = (-.38484, -.12063, .21128)
    region = TopGraspWorkspace(center)
    heading = math.atan2(center[1], -center[0])
    ask = (-(region.outer+.0001)*math.cos(heading),
           (region.outer+.0001)*math.sin(heading), center[2]+.018)
    result = region.project(ask, center)
    assert math.dist(ask, result) == pytest.approx(.0001)
    assert math.hypot(*result[:2]) == pytest.approx(region.outer)


def test_top_cartesian_feedback_margin_recovers_towards_nearby_cartesian_goal():
    region = TopGraspWorkspace((-.385, -.121, .211))
    actual = (-.348, -.056, .211)
    goal = (-.36, -.06, .211)
    assert region.contains_feedback(actual)
    p = region.next_target(goal, actual)
    assert p == pytest.approx(limit_translation_lead(goal, actual))


def test_top_cartesian_area_and_far_ring_edge_are_connected_in_both_directions():
    center = (-.385, -.121, .211)
    region = TopGraspWorkspace(center)
    cartesian = (center[0]+.034, center[1]+.065, center[2])
    ring = (0., region.inner, center[2])
    other_edge = (0., -region.inner, region.low)
    other_corner = (center[0]+.012, center[1]+.065, region.low)
    for start, goal in ((cartesian, ring), (ring, cartesian), (other_edge, other_corner)):
        p = start
        for _ in range(120):
            target = region.next_target(goal, p)
            assert region.contains_feedback(target)
            assert math.dist(p, target) <= .012+1e-9
            p = target
        assert math.dist(p, goal) < .001


def test_nearby_grasp_solver_rejects_large_joint_jump_and_accepts_shorter_lead():
    settings = docker_settings(fixed_grasp_vr=True).lebai
    model = MdhPositionModel.from_settings(settings)
    center, q = model.forward(settings.teleop_ready_q)
    solver = MdhReferenceModel(model.tool,
        np.add(settings.soft_joint_min_rad, settings.joint_limit_margin_rad),
        np.subtract(settings.soft_joint_max_rad, settings.joint_limit_margin_rad))
    top = grasp_orientations(q)[1]
    seed = solver.inverse(Pose(p=center, q=top), settings.teleop_ready_q)
    outer = np.add(center, [-.023, -.007, .018])
    full = Pose(p=limit_translation_lead(outer, center, .012), q=top)
    short = Pose(p=limit_translation_lead(outer, center, .006), q=top)
    with pytest.raises(ValueError, match="cartesian_reference_ik_local_limit"):
        solver.inverse(full, seed, local_limit=.10)
    np.testing.assert_allclose(solver.pose(solver.inverse(short, seed, local_limit=.10)).p, short.p, atol=2e-7)


def test_side_limit_slowdown_leaves_inward_and_tangential_axes_responsive():
    region = SideGraspWorkspace((0., 0., 0.))
    actual = (.05, 0., 0.)
    inward = region.next_target((.02, 0., 0.), actual)
    tangent = region.next_target((.05, .03, 0.), actual)
    assert math.dist(inward, actual) == pytest.approx(.012)
    assert math.dist(tangent, actual) == pytest.approx(.012)


@pytest.mark.asyncio
async def test_grasp_abort_revokes_input_without_cancelling_an_entered_read():
    session = object.__new__(DockerGraspSession)
    session.closed = False
    session.binding = object()
    session.authorize = lambda: None
    session.recorder = SimpleNamespace(fatal_error=False, dropped_normal_events=0)
    session.gate = SimpleNamespace(latest=None, revoke=lambda reason: None)
    entered, returned = asyncio.Event(), asyncio.Event()

    async def read(*, read_purpose):
        assert read_purpose == "position_progress"
        entered.set()
        await returned.wait()
        assert session.closed

    session.adapter = SimpleNamespace(
        _read_snapshot=read, _position_health=lambda binding: None,
        _motion_calls=SimpleNamespace(unknown_methods=set()),
        _snapshot_calls=SimpleNamespace(unknown_methods=set()),
        _motion_write_stop_required=True,
    )
    session.follow = AsyncMock()
    worker = session.worker = asyncio.create_task(session.run(object()))
    await entered.wait()
    closing = asyncio.create_task(session.abort("disarm"))
    await asyncio.sleep(0)
    returned.set()
    await closing
    assert worker.result() is None
    session.follow.assert_not_awaited()
    assert session.adapter._motion_write_stop_required


@pytest.mark.asyncio
async def test_grasp_skips_a_completed_stale_read_and_uses_the_next_fresh_one():
    session = object.__new__(DockerGraspSession)
    tcp = Pose(p=(0., 0., 0.), q=(0., 0., 0., 1.))
    start = SimpleNamespace(actual_tcp=tcp)
    old = SimpleNamespace(actual_tcp=tcp, captured_ns=640_000_000)
    fresh = SimpleNamespace(actual_tcp=tcp, captured_ns=990_000_000)
    sample_iter = iter((old, fresh))
    initial = SimpleNamespace(session_id="xr-finite-test", generation=2, hand_pose=tcp)
    moved = Pose(p=(.01, 0., 0.), q=tcp.q)
    session.gate = SimpleNamespace(released=False, latest=SimpleNamespace(
        session_id=initial.session_id, generation=2, seq=2, received_ns=995_000_000, hand_pose=moved,
    ))
    session.binding = SimpleNamespace(generation=2)
    session.clock = lambda: 1_000_000_000
    session.adapter = object()
    session.grasp_pose = "side"
    session.workspaces = {"side": SideGraspWorkspace(tcp.p)}
    session.orientations = {"side": tcp.q}
    session.motion_id = None
    session.next_command = lambda workspace, goal, orientation, sample: (moved, (0.,)*6)
    session.send = AsyncMock(return_value=None)

    async def snapshot(*, following):
        assert following
        sample = next(sample_iter, None)
        if sample is None:
            session.tracking = False
        return sample or fresh

    session.snapshot = snapshot
    await session.follow(initial, start)
    assert session.send.await_count == 1
    assert session.send.await_args.args[2] is fresh


@pytest.mark.asyncio
@pytest.mark.parametrize("write_error", [False, True])
async def test_grasp_switch_yields_display_reads_during_final_revalidation(write_error):
    side = Rotation.from_euler("y", 0.).as_quat()
    top = Rotation.from_euler("y", math.pi/2).as_quat()
    orientations = Slerp([0, 1], Rotation.from_quat([side, top]))(np.linspace(0, 1, 13))
    start = SimpleNamespace(actual_tcp=Pose(p=(0.,)*3, q=tuple(side)), actual_q=(0.,)*6)
    session = object.__new__(DockerGraspSession)
    session.grasp_pose = "side"
    session.workspaces = {"top": SideGraspWorkspace(start.actual_tcp.p)}
    session.orientations = {"top": tuple(top)}
    session.quiet = lambda sample: True
    session.check = lambda: None
    session.switch = SimpleNamespace(grasp_pose="top")
    samples = iter(range(1, 13))
    owner = object()
    paused = False

    def hold():
        nonlocal paused
        paused = True
        return owner

    def release(expected_owner):
        nonlocal paused
        assert expected_owner is owner and paused
        paused = False

    async def solve(*args):
        assert not paused
        return [next(samples)*.01]*6

    async def snapshot():
        assert paused
        return start

    async def send(method, target, sample, live):
        assert paused and method == "movel" and live()
        if write_error:
            raise TimeoutError
        return 1

    session.adapter = SimpleNamespace(
        _position_math=solve, _joints_inside_limits=lambda q: True,
        position_model=SimpleNamespace(
            forward=lambda q: (start.actual_tcp.p, orientations[round(q[0]*100)].as_quat()),
        ),
        _hold_page_reads=hold, _release_page_reads=release,
    )
    session.snapshot = snapshot
    session.send = AsyncMock(side_effect=send)
    session.settle = AsyncMock()
    if write_error:
        with pytest.raises(TimeoutError):
            await session.change_pose(session.switch, start)
        session.settle.assert_not_awaited()
        assert session.grasp_pose == "side"
    else:
        await session.change_pose(session.switch, start)
        session.settle.assert_awaited_once()
        assert session.grasp_pose == "top"
    session.send.assert_awaited_once()
    assert not paused
