"""End-effector geometry, without client setup or motion calls."""
import math

import pytest
from scipy.spatial.transform import Rotation

from app.control.docker_grasp_session import grasp_orientations
from tests.control.test_ar60_smooth import setup


@pytest.mark.parametrize('sign', [-1, 1])
def test_compensated_roll_holds_eccentric_tcp(sign):
    from candidates.tool import ToolGeometry
    s, _, w, k, _ = setup()
    model = s.adapter.position_model
    point = k.actual_tcp.p
    geometry = ToolGeometry(model, s.kinematics, w, s.orientations['top'])
    q = k.actual_q
    for _ in range(10):
        q = geometry.roll(q, q, point, sign)
        p, ori = model.forward(q)
        assert math.dist(p, point) < .0005
    turn = Rotation.from_quat(k.actual_tcp.q).inv()*Rotation.from_quat(ori)
    assert turn.as_rotvec() == pytest.approx((0, 0, math.radians(sign*20)), abs=1e-6)
    with pytest.raises(ValueError):
        geometry.roll(q, q, point, 0)
    with pytest.raises(ValueError):
        geometry.roll(q, k.actual_q, point, sign)


def test_down_grasp_at_noncentral_heading_can_pass_in_place():
    from candidates.tool import ToolGeometry
    s, _, w, k, _ = setup()
    model = s.adapter.position_model
    q = (.37+.18, .8, -1.6, .8-math.pi, math.pi/2, 0.)
    p, ori = model.forward(q)
    from app.control.real_arm_sweep import SiteArmSweepWorkspace
    ref, ready = model.forward((.37, *q[1:]))
    workspace = SiteArmSweepWorkspace(ref, .37, tuple(x-.4 for x in ref),
                                      tuple(x+.4 for x in ref),use_site_box=True)
    assert abs(workspace.heading(p)) > math.radians(5)
    geometry = ToolGeometry(model, s.kinematics, workspace, grasp_orientations(ready)[1])
    plan = geometry.downward(q)
    assert plan is not None and plan.withdrawal_m == 0
    assert len(plan.turn) >= 24
    pt, rotation = model.forward(plan.turn[-1])
    assert pt == pytest.approx(p, abs=.0005)
    assert Rotation.from_quat(rotation).apply([0,0,1]) == pytest.approx([0,0,-1],abs=1e-6)


def test_down_grasp_cannot_silently_move_or_return_unchecked_pose():
    from candidates.tool import ToolGeometry
    s, _, w, k, _ = setup()
    model = s.adapter.position_model
    geometry = ToolGeometry(model, s.kinematics, w, s.orientations['top'])
    assert geometry.downward(k.actual_q) is None
    plan = geometry.downward(k.actual_q, search_inward=True)
    assert plan is None  # no passing route in this narrow fixture
    with pytest.raises(ValueError):
        geometry.downward((float('nan'), *k.actual_q[1:]))
