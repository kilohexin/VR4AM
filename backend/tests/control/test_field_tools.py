"""Calibrated synthetic kinematics, no network or hardware."""
import math
import os
from types import SimpleNamespace as NS

import pytest
from scipy.spatial.transform import Rotation

from app.control.docker_grasp_session import WRIST_LEAD_RAD, grasp_orientations
from app.control.finite_position_types import PositionIntent
from app.control.real_arm_sweep import SiteArmSweepWorkspace
from app.schemas.messages import Pose
from tests.control.test_ar60 import rig

if os.environ.get('FIELD_TEST_PACKAGE'):
    from app.v11.field_session import DirectFieldSession as Session
else:
    from app.control.ar60_smooth import SmoothSweepSession
    from candidates.field_tools import FieldTools

    class Session(FieldTools, SmoothSweepSession):
        pass


def setup():
    base, _, _, sample, clock = rig()
    beat = NS(received_ns=clock.now_ns(), frame=NS(session_id='quest-test', tracking_valid=True,
              visibility='visible', right=NS(grip=False, trigger=0.), left_trigger=0.))
    s = Session(base.adapter, base.binding, heartbeat=lambda:beat, clock=clock.now_ns,
                authorize=lambda:None, recorder=None)
    return s, sample, beat.frame, clock


def place(s, joints):
    point, quat = s.adapter.position_model.forward(joints)
    return NS(actual_q=joints, target_q=joints, actual_tcp=Pose(p=point, q=quat))


@pytest.mark.parametrize('sign', [-1, 1])
def test_roll_keeps_initial_eccentric_tcp_and_rechecks_direction(sign):
    s, sample, frame, clock = setup()
    frame.right.trigger, frame.left_trigger = float(sign > 0), float(sign < 0)
    if os.environ.get('FIELD_TEST_PACKAGE') or sign > 0:
        s.offer(PositionIntent('xr-finite-test', 1, 1, clock.now_ns(), 'held', (0.,)*3,
                               spin=sign, sweep=(0.,)*3))
    else:
        # The frozen application schema is deliberately positive-only.
        s.gate.latest = NS(spin=sign, sweep=(0.,)*3)
        s.gate.released = False
    planned = s.gate.latest
    assert s._motion_intent_current(planned)
    w, origin = s.workspaces['side'], sample.actual_tcp
    for _ in range(10):
        pose, q = s.wrist_command(w, sample)
        sample = place(s, q)
        assert math.dist(sample.actual_tcp.p, origin.p) < .0005
        assert pose.p == origin.p
        s.tool_roll = s.wrist_roll(pose.p, pose.q)
    delta = Rotation.from_quat(origin.q).inv() * Rotation.from_quat(sample.actual_tcp.q)
    assert delta.as_rotvec() == pytest.approx((0., 0., sign*10*WRIST_LEAD_RAD), abs=1e-6)
    frame.right.trigger = frame.left_trigger = 1.
    assert not s._motion_intent_current(planned) and not s._tool_controls_neutral()
    assert s.wrist_command(w, sample) is None
    frame.right.trigger, frame.left_trigger = float(sign < 0), float(sign > 0)
    assert not s._motion_intent_current(planned)
    clock.advance_ms(100)
    assert not s._trigger_held()


def test_roll_refuses_unverified_target_and_wrong_trigger():
    s, x, frame, clock = setup()
    frame.left_trigger = 1.
    right = PositionIntent('xr-finite-test', 1, 1, clock.now_ns(), 'held', (0.,)*3,
                           spin=1., sweep=(0.,)*3)
    with pytest.raises(ValueError, match='position_spin_requires_trigger'):
        s.offer(right)
    frame.left_trigger, frame.right.trigger = 0., 1.
    s.offer(right)
    x.target_q = (x.actual_q[0]+.01, *x.actual_q[1:])
    assert s.wrist_command(s.workspaces['side'], x) is None
    assert not s.steps


def off_center(s):
    q = (.55, .8, -1.6, .8-math.pi, math.pi/2, 0.)
    ref, ready = s.adapter.position_model.forward((.37, *q[1:]))
    w = SiteArmSweepWorkspace(ref, .37, tuple(x-.4 for x in ref), tuple(x+.4 for x in ref),
                              use_site_box=True)
    s.workspaces = dict(side=w, top=w)
    s.orientations = dict(zip(('side', 'top'), grasp_orientations(ready), strict=True))
    sample = place(s, q)
    assert abs(w.heading(sample.actual_tcp.p)) > math.radians(5)
    return sample


def test_noncentral_switch_both_ways_stays_in_place():
    s, _, _, _ = setup()
    x = off_center(s)
    point = x.actual_tcp.p
    for desired in ('top', 'side'):
        target = Pose(p=point, q=s.orientation_at(desired, point, roll=0.))
        path = s.grasp_switch_path(target, x)
        assert len(path) >= 24
        for pose, joints in path:
            x = place(s, joints)
            assert math.dist(x.actual_tcp.p, point) <= .001
            assert pose.p == pytest.approx(point, abs=1e-6)
        s.grasp_pose = desired
        axis = Rotation.from_quat(x.actual_tcp.q).apply([0, 0, 1])
        expected = Rotation.from_quat(target.q).apply([0, 0, 1])
        assert axis == pytest.approx(expected, abs=1e-5)
        assert axis[2] == pytest.approx(-1 if desired == 'top' else 0, abs=.005)


@pytest.mark.asyncio
async def test_unreachable_switch_never_withdraws_or_sends():
    s, x, _, _ = setup()
    await s.change_pose(NS(grasp_pose='top'), x)
    assert s.reason == 'grasp_switch_unreachable'
    assert s.grasp_pose == 'side' and not s.steps


def test_switch_rejects_intermediate_singularity_and_translation(monkeypatch):
    s, _, _, _ = setup()
    x = off_center(s)
    p = x.actual_tcp.p
    goal = Pose(p=p, q=s.orientation_at('top', p, roll=0.))
    with pytest.raises(ValueError):
        s.grasp_switch_path(Pose(p=(p[0]+.01, *p[1:]), q=goal.q), x)
    checked = []
    def guard(q):
        checked.append(tuple(q))
        return len(checked) == 35
    monkeypatch.setattr(s.adapter, '_cartesian_singularity_guarded', guard)
    with pytest.raises(ValueError, match='grasp_tool_joint_limit'):
        s.grasp_switch_path(goal, x)
    assert len(checked) == 35
