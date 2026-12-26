"""Distinct release and turn times need distinct baselines on the same sweep."""
import pytest


@pytest.mark.parametrize('sign',[-1,1])
def test_following_error_uses_the_same_hand_and_interpolated_feedback(sign):
    from candidates.coast_report import tracking
    from candidates.chase_trials import scenarios
    from dataclasses import asdict
    c=next(s for s in scenarios('coast') if s.case=='wide' and s.sign==sign)
    # Hand reaches its end in 2.4/2.8 seconds, arm does the same 200 ms later.
    duration=c.span/2.8
    points=[[t,c.start_yaw+sign*yaw] for t,yaw in
            ((.004,0.),(.2,0.),(.2+duration,c.span),(3.,c.span))]
    values=tracking(dict(scenario=asdict(c),radius=.4,samples=points))
    assert values['arc_error_mean_mm']==pytest.approx(960*.2/2.8,abs=.1)
    assert values['arc_error_max_mm']==224.
    assert values['arc_error_1s_mm']==64.


def test_turn_separates_wait_before_first_reverse_command_from_braking():
    from candidates.coast_report import phase_metrics
    row=dict(radius=.4,case="turn",scenario=dict(sign=-1,onset=.8,end=1.6),
             samples=[[.79,-.29,-1.],[.81,-.31,-1.],[.9,-.4,-.4],[1.,-.43,0.],
                      [1.1,-.4,.4],[1.3,-.35,.4],[1.6,-.32,0.]],
             writes=[[.76,-.6],[.84,-.65],[.90,-.38],[.98,-.40],[1.15,-.25]])
    result=phase_metrics(row)
    assert result["event_mmps"]==400.
    assert result["command_delay_ms"]==100
    assert result["before_command_mm"]==40.
    assert result["after_command_mm"]==12.
    assert result["goal_drift_mm"]==8.
    row["writes"]=row["writes"][:2]
    with pytest.raises(ValueError,match="no_reverse"):
        phase_metrics(row)


def test_release_uses_tcp_chord_to_last_sent_goal():
    from candidates.coast_report import phase_metrics
    row=dict(radius=.4,case="peak_release",scenario=dict(sign=1,end=.8),
             samples=[[.76,.4,1.],[.84,.6,1.]],writes=[[.68,.7],[.77,1.]])
    result=phase_metrics(row)
    assert result["event_mmps"]==400.
    assert result["pending_chord_mm"]==197.9
    assert result["last_write_age_ms"]==30.


def test_turning_point_frame_is_not_first_reversing_frame():
    from candidates.coast_report import first_update
    row=dict(writes=[[.68,0,0,0,1,.18],[.761,0,0,0,2,.194]],
             hand_frames=[33,37])
    assert first_update(row,.74)==dict(first_frame_ms=0,first_post_turn_lead_mm=194.)
    row['hand_frames'][1]=38
    assert first_update(row,.74)['first_frame_ms']==20


def test_pairing_rejects_a_different_hand_wave_or_round():
    from candidates.coast_report import paired
    base=dict(profile="medium",run=1,scenario=dict(case="turn",sign=1,onset=.8))
    candidate=dict(base,profile="coast")
    assert paired([candidate,base])==[(base,candidate)]
    for other in (dict(candidate,run=2),dict(candidate,scenario=dict(base["scenario"],onset=.86)),base):
        with pytest.raises(ValueError):
            paired([base,other])
