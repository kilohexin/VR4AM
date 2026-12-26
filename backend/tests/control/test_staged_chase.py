"""Offline regression for the independent staged chase and paired traces."""
import math

import numpy as np
import pytest
from app.commissioning.finite_position_site import MdhPositionModel
from app.control.docker_grasp_session import ArmSweepWorkspace
from app.digital_twin.docker_runtime import docker_settings
from candidates.chase200 import SpatialChase
from candidates.chase_trials import scenarios, summarize


def fixture(profile="staged"):
    settings = docker_settings(fixed_grasp_vr=True).lebai
    model = MdhPositionModel.from_settings(settings)
    q = np.array(settings.teleop_ready_q)
    p, orientation = model.forward(q)
    w = ArmSweepWorkspace(p)
    return SpatialChase(settings, model, w, orientation, profile=profile), q, p


@pytest.mark.parametrize('sign',[-1,1])
def test_short_first_target_launch_then_sustained_then_hold(sign):
    plan,q,p = fixture()
    v = np.zeros(6)
    for i in range(26):
        t = i*.02
        plan.observe(t,p,(sign*3.04*t,0.,0.))
        if i==5:
            assert plan.plan(t,t,q,q,v).lead <= .065
        if i==15:
            v[0] = .33*sign
            assert plan.plan(t,t,q,q,v).lead < .145
    v[0] = 1.25*sign
    result=plan.plan(.50,.50,q,q,v)
    assert result.lead==pytest.approx(.200)
    assert result.joints[0]*sign>0
    for i in range(26,32):
        plan.observe(.02*i,p,(sign*1.52,0.,0.))
    hold=plan.plan(.62,.62,q,q,v)
    assert .06 < hold.lead <= .160001
    assert hold.joints[0]*sign>0
    plan.release()
    assert plan.plan(.72,.72,q,q,v) is None
    plan.observe(.75,p,(0.,0.,0.))
    plan.observe(.77,p,(sign*1.52,0.,0.))
    assert plan.plan(.77,.77,q,q,v).lead<=.065


def test_no_boost_without_robot_motion_or_with_a_sample_gap():
    plan,q,p=fixture()
    for i in range(26):
        plan.observe(i*.02,p,(i*.060,0.,0.))
    assert plan.plan(.50,.50,q,q,np.zeros(6)).lead<=.11
    with pytest.raises(ValueError,match='invalid_grip_sample'):
        plan.observe(.61,p,(1.52,0.,0.))
    assert plan.plan(.62,.62,q,q,np.zeros(6)) is None
    with pytest.raises(ValueError,match='grip_zero_required'):
        plan.observe(.7,p,(1.4,0.,0.))


def test_reverse_and_freshness_take_precedence():
    plan,q,p=fixture()
    for i in range(26):
        plan.observe(i*.02,p,(i*.06,0.,0.))
    v=np.array([1.2,0,0,0,0,0])
    plan.observe(.52,p,(1.48,0.,0.))
    assert plan.plan(.52,.4,q,q,v) is None
    assert plan.plan(.52,.52,q,q,v).lead<=.018
    plan.observe(.56,p,(1.35,0.,0.))
    plan.observe(.63,p,(1.22,0.,0.))
    back=plan.plan(.63,.63,q,q,v)
    assert back.reversing and back.lead<=.018 and back.joints[0]<0


def test_distance_taper_and_caps():
    from candidates.staged_chase import staged_budget
    from candidates.chase200 import lead_budget
    for v in (0.,.1,.3,.5,.6):
        for steady in (False,True):
            seq = [staged_budget(i*.001,v,.60,steady) for i in range(801)]
            assert seq==sorted(seq)
            assert seq[0]==0 and max(seq)<=.200001
            assert max(np.diff(seq))<=.0011
            for i in range(0,101):
                assert seq[i]==pytest.approx(lead_budget(.001*i,v,False))
            assert all(x<=i*.001+1e-9 for i,x in enumerate(seq))


def test_paired_inputs_identical_and_incomplete_rounds_rejected():
    assert scenarios('stage')==scenarios('burst')+scenarios('reserve')
    with pytest.raises(ValueError,match='matrix'):
        summarize([], 'stage')

def test_sustained_traverse_reuses_the_same_input_in_both_directions():
    from candidates.chase_trials import input_at
    traces=scenarios('traverse')
    assert len(traces)==4 and len(set(traces))==4
    for c in traces:
        assert input_at(c,0.)==(0.,0.,0.)
        assert input_at(c,.50)==pytest.approx((1.4*c.sign,0.,0.))
        assert c.start_yaw==-1.2*c.sign
        assert c.start_yaw+input_at(c,1.)[0]==pytest.approx(1.2*c.sign)


def test_pause_does_not_earn_full_speed_and_rotation_reset_drops_history():
    from candidates.staged_chase import SweepHistory
    h=SweepHistory()
    for i in range(26):
        h.observe(i*.02,0.,.4,False)
    assert h.age(.50)==0 and not h.sustained(1.,.4)
    for i in range(26,40):
        h.observe(i*.02,(i-25)*.04,.4,False)
    assert h.sustained(1.,.4) and not h.sustained(-1.,.4)
    h.observe(.80,.48,.4,True)
    assert not h.sustained(-1.,.4) and h.age(.8)==0


def test_deceleration_recovery_is_measured_in_the_last_160mm():
    from candidates.chase_trials import terminal_metrics
    # End at 1 rad, 400 mm radius. Ignore early speed fluctuations.
    samples=[[0.,0.,.7],[.1,.2,0.],[.2,.61,.4],[.25,.71,.2],
             [.30,.78,.30],[.35,.84,.10],[.4,.90,.1],[.45,.96,0.]]
    result=terminal_metrics(samples,1.,.4)
    assert result['terminal_rebound_mmps']==40.
    assert result['terminal_stall_ms']==10  # At 440 ms, 8 mm/s with 25.6 mm still to go.


def test_medium_distance_reserve_does_not_change_far_or_near_stage():
    from candidates.staged_chase import staged_budget, medium_budget
    for v in (0.,.15,.30,.45,.6):
        for sustained in (True, False):
            gaps=[i*.001 for i in range(801)]
            old=[staged_budget(g,v,.55,sustained) for g in gaps]
            new=[medium_budget(g,b) for g,b in zip(gaps,old)]
            assert new==sorted(new) and max(np.diff(new))<.0011
            assert new[:101]==old[:101] and new[430:]==old[430:]
            assert all(0<=a<=b for a,b in zip(new,old))
    assert medium_budget(.34,.159)<.14
    assert medium_budget(.32,.143)<.13


def test_plan_at_motionless_hold_cannot_reopen_high_stage():
    s,q,p=fixture("medium")
    for i in range(30):
        s.observe(i*.02,p,(min(i*.070,1.5),0.,0.))
    cmd=s.plan(.58,.58,q,q,np.array([1.3,0,0,0,0,0]))
    assert .06 < cmd.lead<=.16
    s.release()
    assert s.plan(.68,.68,q,q,np.zeros(6)) is None

@pytest.mark.parametrize('sign', [-1,1])
def test_full_reach_from_shifted_start_remains_in_the_original_workspace(sign):
    from candidates.chase_trials import scenarios, input_at
    trace=next(c for c in scenarios('across') if c.sign==sign)
    s,q,p=fixture('medium')
    q[0]=trace.start_yaw
    p=s.model.forward(q)[0]
    assert s.w.heading(p)==pytest.approx(trace.start_yaw)
    for i in range(36):
        t=i*.02
        s.observe(t,p,input_at(trace,t))
    q[0]+=sign*.34
    speed=np.zeros(6)
    speed[0]=sign*1.28
    result=s.plan(.701,.700,q,q,speed)
    assert result.lead==pytest.approx(.20)
    actual=s.model.forward(result.joints)[0]
    assert s.w.contains_feedback(actual) and (result.joints[0]-q[0])*sign>0
    assert s.w.heading(s.goal)==pytest.approx(trace.start_yaw+sign*1.96)


def test_boundary_and_quick_reversal_never_reuse_sweep_history():
    from candidates.staged_chase import SweepHistory
    h=SweepHistory()
    for i in range(20):
        h.observe(i*.02,min(.9,i*.07),.40,False)
    assert not h.sustained(1.,.4)
    h.observe(.40,.88,.4,False)
    assert not h.sustained(1.,.4)


def test_boost_needs_two_moving_feedback_samples_and_stable_direction():
    s,q,p=fixture("confirmed")
    v=np.array([1.30,0.,0.,0.,0.,0.])
    # Shift only the start as in the long traverse.
    q[0]=-1.20
    p=s.model.forward(q)[0]
    for i in range(31):
        s.observe(.02*i,p,(i*.056,0.,0.))
    first=s.plan(.60,.60,q,q,v)
    assert first.lead<=.160001
    for i in range(31,36):
        s.observe(.02*i,p,(i*.056,0.,0.))
    second=s.plan(.701,.70,q,q,v)
    assert second.lead==pytest.approx(.2)
    for i in range(36,41):
        s.observe(.02*i,p,(i*.056,0.,0.))
    assert s.plan(.801,.68,q,q,v) is None
    s.observe(.82,p,(2.30,0.,0.))
    assert s.plan(.821,.821,q,q,v).lead<=.160001


def test_confirmed_comparison_pairs_both_release_phases():
    traces=scenarios("confirmation")
    assert len(traces)==6
    for sign in (1,-1):
        assert sorted(c.end for c in traces if c.sign==sign)==[.70,.81,5.]
