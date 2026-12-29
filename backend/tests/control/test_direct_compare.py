"""Offline planner checks for direct endpoint versus tapered approach."""
import math

import pytest

from candidates.docker_direct_compare import DirectYaw
from candidates.docker_fixed_grip import planner


def setup_direct(yaw):
    plan, q = planner(DirectYaw)
    p = plan.model.forward(q)[0]
    plan.observe(0., p, (0., 0., 0.))
    plan.observe(.02, p, (yaw, 0., 0.))
    return plan, q, p


@pytest.mark.parametrize('yaw', [-.42,.42,-1.4,1.4])
def test_direct_sends_endpoint_or_exact_saturated_arc(yaw):
    plan,q,p=setup_direct(yaw)
    result=plan.plan(.03,.022,q,q,[0.]*6)
    assert result.joints[0]==pytest.approx(math.copysign(min(abs(yaw),.5,.2/math.hypot(*p[:2])),yaw))
    assert result.distance<=.2
    assert plan.plan(.04,.031,q,q,[0.]*6) is None


def test_direct_retains_input_age_and_prior_joint_limits():
    plan,q,p=setup_direct(1.)
    assert plan.plan(.13,.125,q,q,[0.]*6) is None
    prior=q.copy()
    prior[0]-=.25
    proposal=plan.plan(.14,.135,q,prior,[0.]*6)
    assert proposal is None
    plan,q,p=setup_direct(1.)
    proposal=plan.plan(.03,.025,q,prior,[0.]*6)
    assert abs(proposal.joints[0]-prior[0])*math.hypot(*p[:2])<=.20000001


def test_direct_never_accepts_mixed_axis_targets():
    plan,q,p=setup_direct(.12)
    plan.observe(.04,p,(.12,-.01,.01))
    with pytest.raises(ValueError,match='pure_yaw'):
        plan.plan(.05,.041,q,q,[0.]*6)
