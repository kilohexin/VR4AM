import pytest

from candidates.chase_trials import scenarios, input_at, signed_samples
from candidates.docker_chase200 import hand_input


def test_mirrored_mixed_motion_only_changes_sign_or_retraction_onset():
    cases = scenarios("phase")
    assert len(cases)==6 and len(set(cases))==6
    for c in cases:
        for frame in range(200):
            t=frame*.02
            yaw,r,z=input_at(c,t)
            assert yaw==pytest.approx(c.sign*hand_input("mixed",t)[0])
            if c.onset==1.1:
                assert (r,z)==pytest.approx(hand_input("mixed",t)[1:])
        assert input_at(c,c.onset)[1:]==pytest.approx((.035,.03))
        assert input_at(c,c.onset+.66)[1:]==pytest.approx((-.065,.083))


def test_mirror_preserves_world_feedback_and_does_not_hide_reversals():
    from candidates.chase_results import sweep_drawdown
    data=[[0.,0.,0.,.3,.4,.1],[.2,-.70,-1.,.3,.4,.1],[.3,-.66,.5,.3,.4,.1]]
    mirrored=signed_samples(data,-1)
    assert mirrored[-1]==[.3,.66,-.5,.3,.4,.1]
    assert sweep_drawdown(mirrored)==20.
    assert data[-1][1]==-.66
    with pytest.raises(ValueError):
        signed_samples(data,0)


def test_reserve_preserves_far_reach_and_near_grasp():
    from candidates.chase200 import reserve_budget
    assert reserve_budget(.65,.200)==pytest.approx(.2)
    assert reserve_budget(.48,.19)==pytest.approx(.145)
    assert reserve_budget(.13,.06)==.06
    assert reserve_budget(.5,.018)==.018
    vals=[reserve_budget(i*.001,.2) for i in range(801)]
    assert vals==sorted(vals)
    assert max(b-a for a,b in zip(vals,vals[1:]))<.001


def test_release_traces_have_the_same_prefix():
    cases=scenarios("reserve")
    assert len(set(cases))==len(cases)
    for c in cases:
        for i in range(int(c.end/.02)):
            t=i*.02
            x,y,z=hand_input(c.case,t)
            assert input_at(c,t)==pytest.approx((c.sign*x,y,z))
    assert len({c.end for c in cases if c.case=='peak_release'})>=3


def test_partial_phase_and_unmatched_reserve_are_rejected():
    from candidates.chase_trials import summarize
    for mode in ('phase','reserve'):
        with pytest.raises(ValueError,match='matrix'):
            summarize([],mode)


def test_outstanding_metric_uses_the_last_sent_target_not_the_next_one():
    from candidates.chase_trials import outstanding
    r = dict(radius=.4, writes=[[.1,-.2],[.3,-.5]],
             samples=[[0.,0.],[.2,-.1],[.4,-.3]])
    assert outstanding(r,.2)==pytest.approx(40.)
    assert outstanding(r,.25)==pytest.approx(20.)
    assert outstanding(r,.3)==pytest.approx(120.)
    with pytest.raises(ValueError):
        outstanding(r,.5)


def test_reserve_cannot_enlarge_a_command_or_skip_a_release():
    from candidates.chase200 import reserve_budget
    for gap in [0.,.07,.3,.5,.58,.9]:
        for lead in [.007,.018,.06,.128,.2]:
            assert 0 < reserve_budget(gap,lead)<=lead


def test_matched_pair_excludes_an_invalid_hand_frame():
    from candidates.chase_trials import check_frames, Scenario
    trace=Scenario("wide",-1,4.2)
    row=dict(hand_frames=[10],writes=[[.215,0.,-.56]])
    check_frames(trace,row)
    for invalid in (-1,11,4,10.0):
        with pytest.raises(ValueError):
            check_frames(trace,dict(row,hand_frames=[invalid]))


def test_early_release_does_not_require_a_later_reversal_window():
    from candidates.sweep_results import metrics
    r=dict(case="peak_release",radius=.4,release=.46,complete=True,cap=.2,
           writes=[[.1],[.2]], rebase=True, round=1,
           samples=[[.40,0.,0.,0.,0.,.1],[.50,.1,0.,.1,0.,.1],[1.7,.1,0.,.1,0.,.1]])
    d=metrics(r)
    assert d["reverse_ms"] is None and d["forward_mm"] is None
    assert d["residual_mm"]==40.


def test_burst_reaches_full_angle_before_the_early_release():
    cases=scenarios('burst')
    assert len(cases)==4 and len(set(cases))==4
    for c in cases:
        assert input_at(c,0)==(0.,0.,0.)
        assert input_at(c,.3)==pytest.approx((c.sign*1.52,0.,0.))
        assert input_at(c,.36)==input_at(c,.30)
        assert input_at(c,.1)[0]==pytest.approx(c.sign*1.52/3)


def test_reserve_really_keeps_the_200mm_long_range():
    from candidates.chase200 import SpatialChase
    from app.digital_twin.docker_runtime import docker_settings
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.docker_grasp_session import ArmSweepWorkspace
    cfg=docker_settings(fixed_grasp_vr=True).lebai
    model=MdhPositionModel.from_settings(cfg)
    q=cfg.teleop_ready_q
    p,ori=model.forward(q)
    for c in scenarios("burst"):
        s=SpatialChase(cfg,model,ArmSweepWorkspace(p),ori,profile='reserve')
        for i in range(16):
            s.observe(i*.02,p,input_at(c,i*.02))
        cmd=s.plan(.30,.30,q,q,(0.,)*6)
        assert cmd.lead==pytest.approx(.2)
        assert cmd.distance<=.2 and cmd.joints[0]*c.sign>0
        s.release()
        assert s.plan(.4,.4,q,q,(0.,)*6) is None
