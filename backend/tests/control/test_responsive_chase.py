"""Offline checks around the measured change of direction and release."""
import math
import numpy as np
import pytest

from app.digital_twin.docker_runtime import docker_settings
from app.commissioning.finite_position_site import MdhPositionModel
from app.control.docker_grasp_session import ArmSweepWorkspace
from candidates.chase200 import SpatialChase


def setup_plan(profile="responsive"):
    settings = docker_settings(fixed_grasp_vr=True).lebai
    model = MdhPositionModel.from_settings(settings)
    q = np.array(settings.teleop_ready_q)
    p, orientation = model.forward(q)
    w = ArmSweepWorkspace(p)
    return SpatialChase(settings, model, w, orientation, profile=profile), q, p


@pytest.mark.parametrize("sign", [1, -1])
@pytest.mark.parametrize("profile", ["responsive", "pace"])
def test_early_brake_is_not_an_early_flip(sign,profile):
    s, q, p = setup_plan(profile)
    v = np.zeros(6)
    v[0] = sign
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.1*sign,0.,0.))
    s.observe(.04,p,(1.078*sign,0.,0.))
    first = s.plan(.05,.05,q,q,v)
    assert not first.reversing and not s.last_rebase
    assert first.joints[0]*sign > 0 and first.lead <= .018
    s.observe(.08,p,(1.02*sign,0.,0.))
    s.observe(.14,p,(.94*sign,0.,0.))
    back = s.plan(.15,.15,q,q,v)
    assert back.reversing and back.joints[0]*sign < 0 and back.lead <= .018
    s.release()
    assert s.plan(.25,.25,q,q,v) is None


@pytest.mark.parametrize('retreat', [.002,0.,-.01])
def test_tiny_jitter_does_not_cancel_the_chase(retreat):
    s,q,p=setup_plan()
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.5,0.,0.))
    s.observe(.04,p,(1.5-retreat,0.,0.))
    v=np.zeros(6)
    assert s.plan(.04,.04,q,q,v).lead==pytest.approx(.2)
    s.observe(.11,p,(1.5-retreat,0.,0.))
    v[0]=1.3
    assert .06 < s.plan(.14,.14,q,q,v).lead < .14


def test_extension_allocation_preserves_operator_endpoint():
    results=[]
    for profile in ("balanced","responsive"):
        s,q,p=setup_plan(profile)
        s.observe(0.,p,(0.,0.,0.))
        s.observe(.02,p,(1.52,.035,.030))
        goal = s.goal
        cmd=s.plan(.02,.02,q,q,np.zeros(6))
        loc=s.model.forward(cmd.joints)[0]
        assert goal==s.goal and cmd.distance<=cmd.lead<=.20
        assert 0<cmd.joints[0]<=.270001 and s.w.contains_feedback(loc)
        results.append((math.hypot(*loc[:2]),loc[2]))
    assert all(a>b for a,b in zip(results[1],results[0]))


def test_missing_or_duplicate_comparison_is_rejected():
    from candidates.chase_results import report
    with pytest.raises(ValueError,match='matrix'):
        report([],mode='responsive')

def test_pace_keeps_launch_but_discounts_high_speed():
    s,q,p=setup_plan('pace')
    v=np.zeros(6)
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.52,0.,0.))
    v[0]=.65
    assert s.plan(.02,.02,q,q,v).lead==pytest.approx(.200)
    s.observe(.09,p,(1.52,0.,0.))
    s.observe(.13,p,(1.52,0.,0.))
    v[0]=1.45
    assert .14 < s.plan(.13,.13,q,q,v).lead < .16


def test_edge_then_slide_and_retreat_do_not_accumulate_boundary_debt():
    s,q,p=setup_plan('pace')
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(.1,.12,.01))
    edge=s.goal
    assert math.hypot(*edge[:2])==pytest.approx(s.w.outer)
    s.observe(.04,edge,(.2,.13,.06))
    assert s.w.heading(s.goal)==pytest.approx(.2)
    assert s.goal[2]==pytest.approx(p[2]+.06)
    s.observe(.06,s.goal,(.2,.11,.06))
    assert math.hypot(*s.goal[:2])==pytest.approx(s.w.outer-.02)


def test_late_feedback_new_grip_and_subthreshold_retreat():
    s,q,p=setup_plan('pace')
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.,0.,0.))
    s.observe(.04,p,(.98,0.,0.))
    assert s.brake_until>.04
    assert s.plan(.05,-.06,q,q,np.zeros(6)) is None
    s.release()
    assert s.brake_until<0
    s.observe(.07,p,(0.,0.,0.))
    assert s.plan(.07,.07,q,q,np.zeros(6)) is None


def test_mixed_release_path_matches_same_motion_prefix():
    from candidates.docker_chase200 import hand_input
    for i in range(30):
        assert hand_input("mixed_release",i*.020)==hand_input("mixed",i*.020)

def test_radial_turn_keeps_the_sweep_and_caps_only_return():
    s,q,p=setup_plan('axis')
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.3,.035,.03))
    s.observe(.04,p,(1.4,.019,.035))
    s.observe(.06,p,(1.45,-.070,.05))
    assert s.last_rebase[1]==(1,)
    retained=s.goal
    cmd=s.plan(.06,.06,q,q,np.zeros(6))
    pt=s.model.forward(cmd.joints)[0]
    assert cmd.reversing and cmd.joints[0]>.15
    assert 0 < math.hypot(*p[:2])-math.hypot(*pt[:2])<=.018001
    assert pt[2]>p[2]
    assert s.goal==retained
    s.release()
    assert not s.turn_axes


def test_axis_keeps_full_turn_brake_for_base_reversal():
    s,q,p=setup_plan('axis')
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.2,.03,.035))
    s.observe(.04,p,(1.,.04,.05))
    cmd=s.plan(.04,.04,q,q,np.zeros(6))
    assert cmd.reversing and cmd.lead<=.018 and cmd.joints[0]<0


def test_axis_and_pace_match_on_identical_pure_sweeps():
    for t,yaw in ((.02,1.52),(.04,-1.52)):
        outputs=[]
        for mode in ('pace','axis'):
            s,q,p=setup_plan(mode)
            s.observe(0.,p,(0.,0.,0.))
            s.observe(t,p,(yaw,0.,0.))
            outputs.append(s.plan(t,t,q,q,np.array([1.,0.,0.,0.,0.,0.])))
        assert outputs[0]==outputs[1]

def test_lateral_trough_uses_live_radius_in_return_window():
    from candidates.chase_results import lateral_trough
    assert lateral_trough([[1.19,0,0,.3,.4,0],[1.2,0,1,.3,.4,0],
                           [1.41,0,.6,.4,0,0],[1.69,0,2,.4,0,0],
                           [1.71,0,0,.4,0,0]])==240.
    with pytest.raises(ValueError,match='missing_return_window'):
        lateral_trough([[1.,0,1,.4,0,0]])


def test_sweep_drawdown_catches_a_short_reversal_outside_return_window():
    from candidates.chase_results import sweep_drawdown
    data=[[0.,0.,0.,.4,0.,0.],[1.,.9,0.,.4,0.,0.],[2.,.85,0.,.4,0.,0.],
          [2.1,.81,0.,.4,0.,0.],[3.,1.4,0.,.4,0.,0.]]
    assert sweep_drawdown(data)==36.
    assert sweep_drawdown(data[:2])==0.
