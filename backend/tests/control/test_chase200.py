"""The extended reach planner is offline-only; no robot or network needed."""
import math
import numpy as np
import pytest
from app.digital_twin.docker_runtime import docker_settings
from app.commissioning.finite_position_site import MdhPositionModel
from app.control.docker_grasp_session import ArmSweepWorkspace


def fixture():
    from candidates.chase200 import SpatialChase
    settings = docker_settings(fixed_grasp_vr=True).lebai
    model = MdhPositionModel.from_settings(settings)
    q = np.array(settings.teleop_ready_q)
    p, orientation = model.forward(q)
    w = ArmSweepWorkspace(p)
    s = SpatialChase(settings, model, w, orientation)
    return s, w, q, np.zeros(6), p


def test_200_is_shared_and_dynamic():
    from candidates.chase200 import lead_budget
    for closing in (0., .3, .6):
        values = [lead_budget(i*.001, closing, False) for i in range(801)]
        assert values == sorted(values)
        assert values[0] == 0 and values[-1] == pytest.approx(.2)
        assert max(np.diff(values)) <= .001001
        assert values[20] <= .018 and values[100] <= .060
    assert lead_budget(.320, .55, False) < lead_budget(.320, 0., False)
    assert lead_budget(.5, .3, True) <= .018


@pytest.mark.parametrize('hand', [(1.52,0.,0.), (-1.52,0.,0.), (1.50,-.05,.07),
                                  (-1.51,.03,-.07), (0.,-.09,.09),(0.,.042,.03)])
def test_combined_path_and_no_motion_on_release(hand):
    s, w, q, v, p = fixture()
    s.observe(0., p, (0.,0.,0.))
    s.observe(.02, p, hand)
    result = s.plan(.02, .02, q, q, v)
    assert result is not None
    final, _ = s.model.forward(result.joints)
    assert math.dist(p, final) <= .200001
    assert w.contains_feedback(final)
    assert result.lead <= .2
    if abs(hand[0])>1.4:
        assert result.lead == pytest.approx(.2)
        assert abs(result.joints[0]-q[0]) > .15
    for i, change in enumerate((w.heading(final),math.hypot(*final[:2])-math.hypot(*p[:2]),final[2]-p[2])):
        if hand[i]:
            assert change*hand[i] > 0
    s.release()
    assert s.plan(.04, .04, q, q, v) is None
    s.observe(.06, p, (0.,0.,0.))
    assert s.plan(.06, .06, q, q, v) is None


def test_input_feedback_and_branch_guards():
    s,w,q,v,p=fixture()
    with pytest.raises(ValueError):
        s.observe(0.,p,(.2,.1,0.))
    s.observe(.01,p,(0.,0.,0.))
    s.observe(.04,p,(1.5,0.,0.))
    assert s.plan(.05, -.06, q,q,v) is None
    assert s.plan(.15, .14, q,q,v) is None
    assert s.plan(.06, .06, q,[float("nan")]*6,v) is None
    bad=q.copy()
    bad[4]=0
    assert s.plan(.06,.06,q,bad,v) is None


def test_pause_still_chases_reversal_discards_old_direction():
    s,w,q,v,p=fixture()
    s.observe(0.,p,(0.,0.,0.))
    for i in range(1,25):
        s.observe(.02*i,p,(1.5,0.,.04))
    assert s.plan(.48,.48,q,q,v).lead == pytest.approx(.20)
    s.observe(.54,p,(1.50,0.,.04))
    s.observe(.58,p,(1.40,0.,.045))
    candidate = s.plan(.58,.58,q,q,v)
    assert candidate.joints[0] < q[0]
    assert candidate.lead <= .018
    assert s.model.forward(candidate.joints)[0][2]>p[2]
    assert s.plan(.58,.58,q,q,v) is None


def test_waveforms_cover_full_reach_and_mixed_axes():
    from candidates.docker_chase200 import hand_input
    assert hand_input("long",.5)==pytest.approx((1.1,0.,0.))
    assert hand_input("turn",1.)==pytest.approx((.55,0.,0.))
    assert hand_input("wide",.8)[0]>1.45
    assert all(hand_input("mixed",.5))
    assert hand_input("mixed",.8)==hand_input("mixed",1.)
    assert hand_input("mixed",1.8)[1] < hand_input("mixed",1.)[1]
    assert hand_input("mixed",1.8)[2] > hand_input("mixed",1.)[2]


def test_mixed_sweep_decomposes_base_rotation_before_local_ik(monkeypatch):
    s,w,q,v,p=fixture()
    seeds=[]
    original=s.ik.inverse
    def solve(pose,seed,**kw):
        seeds.append(seed[0])
        return original(pose,seed,**kw)
    monkeypatch.setattr(s.ik,'inverse',solve)
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.52,.035,.03))
    result=s.plan(.02,.02,q,q,v)
    assert result.lead==pytest.approx(.2)
    assert len(seeds)<=3 and seeds[0]>.35
    assert q[0]==0


def test_first_turn_is_consumed_at_first_planning_opportunity():
    s,w,q,v,p=fixture()
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.3,0.,0.))
    assert s.plan(.02,.02,q,q,v)
    s.observe(.04,p,(1.,0.,0.))
    s.observe(.12,p,(.7,0.,0.))
    s.observe(.15,p,(.6,0.,0.))
    assert s.plan(.15,.15,q,q,v).lead<=.018
    s.observe(.2,p,(.5,0.,0.))
    s.observe(.26,p,(.4,0.,0.))
    assert s.plan(.26,.26,q,q,v).lead>.018


def test_results_reject_partial_matrix_and_bad_lead():
    from candidates.chase_results import analyze, report
    with pytest.raises(ValueError, match='matrix'):
        report([])
    row = dict(round=1,case='release',profile='adaptive',complete=True,
               release=.70, radius=.4, cap=.200, rebase=True,
               samples=[[t,0.,0.,t,0.,0.] for t in (0.,.69,.71,.72,.75,1.90)],
               plans=[[.10,2.,{}],[.20,1.,{}]],
               writes=[[.10,0.,0.,.5,1,.20,.19],[.20,0.,0.,.5,2,.19,.18]])
    assert analyze(row)['residual_mm']==1200.
    row['writes'][0][-1]=.21
    with pytest.raises(ValueError, match='lead'):
        analyze(row)
    row['writes'][0][-1]=.19
    row['writes'][1][0]=.70
    with pytest.raises(ValueError, match='post_release_target'):
        analyze(row)

def test_peak_release_replays_same_fast_path_until_release():
    from candidates.docker_chase200 import hand_input, DIAGNOSTIC
    assert DIAGNOSTIC['peak_release']==.60
    for i in range(30):
        assert hand_input('peak_release',i*.02)==hand_input('wide',i*.02)

def test_coupled_profile_preserves_sweep_but_limits_secondary_joint_travel():
    s,w,q,v,p=fixture()
    s.profile='coupled'
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,(1.52,.035,.03))
    mixed=s.plan(.02,.02,q,q,v)
    assert mixed.lead==pytest.approx(.2)
    assert max(abs(np.array(mixed.joints[1:4])-q[1:4]))<=.03
    pos=s.model.forward(mixed.joints)[0]
    assert pos[2]>p[2] and math.hypot(*pos[:2])>math.hypot(*p[:2])
    s.release()
    s.observe(.2,p,(0.,0.,0.))
    s.observe(.22,p,(1.52,0.,0.))
    pure=s.plan(.22,.22,q,q,v)
    assert pure.lead==pytest.approx(.2)
    assert pure.joints[1:]==pytest.approx(q[1:])

def test_followup_requires_exact_run_matrix():
    from candidates.chase_results import report
    with pytest.raises(ValueError, match='matrix'):
        report([], mode='diagnostic')
    with pytest.raises(ValueError, match='matrix'):
        report([], mode='coupled')

def test_balanced_profile_shortens_the_whole_mixed_move():
    s,w,q,v,p=fixture()
    s.profile='balanced'
    hand=(1.52,.035,.03)
    s.observe(0.,p,(0.,0.,0.))
    s.observe(.02,p,hand)
    proposal=s.plan(.02,.02,q,q,v)
    assert .06 < proposal.lead < .20
    assert proposal.joints[0]<=.27+1e-8
    pt=s.model.forward(proposal.joints)[0]
    assert pt==pytest.approx(w.next_target(s.goal,p,proposal.lead),abs=1.e-7)
    s.release()
    s.observe(.2,p,(0.,0.,0.))
    s.observe(.22,p,(1.52,0.,0.))
    assert s.plan(.22,.22,q,q,v).lead==pytest.approx(.2)

@pytest.mark.parametrize("yaw", [-1.52,-.6,-.04,.04,.6,1.52])
def test_balanced_does_not_change_the_pure_sweep(yaw):
    s,w,q,v,p=fixture()
    results=[]
    for profile in ('adaptive','balanced'):
        s.release()
        s.profile=profile
        s.observe(0.,p,(0.,0.,0.))
        s.observe(.02,p,(yaw,0.,0.))
        results.append(s.plan(.02,.02,q,q,v))
    assert results[0] is not None and results[0]==results[1]
