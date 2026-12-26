from candidates.chase_trials import scenarios,profiles_for


def test_replay_contains_mirrored_cruise_and_both_reversal_phases():
    assert profiles_for('link')==('field','link')
    waves=scenarios('link')
    assert {c.sign for c in waves if c.case=='wide'}=={1,-1}
    assert {c.onset for c in waves if c.case=='turn'}=={.80,2.}
    assert {c.end for c in waves if c.case=='peak_release'}=={.80,2.}


def test_taper_is_only_for_a_stable_distant_goal_during_catch_up():
    from candidates.sweep_link import linked_budget
    assert .09<linked_budget(.068,.20,.42,.0)<.12
    for gap,v,travel in ((.04,.42,0),(.2,-.42,0),(.2,.05,0),(.2,.42,.01),(.2,.42,-.01)):
        assert linked_budget(.035,gap,v,travel)==.035
    for i in range(20,800):
        gap=i/1000
        lead=min(gap,.060)
        assert lead<=linked_budget(lead,gap,.53,0)<=min(gap,.160)
    assert linked_budget(.20,.6,.46,0)==.20


def test_monotone_braking_is_not_a_valley_and_both_directions_match():
    import pytest
    from candidates.link_report import approach,zone_speed
    for sign in (-1,1):
        row=dict(scenario=dict(sign=sign,start_yaw=0.,span=.4),radius=1.,
                 samples=[],target_rate=[])
        for i in range(11):
            row['samples'].append([i/20,i*.04*sign,(10-i)*sign*.01])
            row['target_rate'].append([i/20,(10-i)*sign*.01])
        result=approach(row)
        assert zone_speed(row)==pytest.approx(36.875)
        assert result['actual_rises']==result['target_rises']==0
        row['samples'][5][2]=0
        assert approach(row)['actual_rebound']==pytest.approx(40)
        assert approach(row)['target_rebound']==0
        row['target_rate'][2][0]+=.001
        with pytest.raises(ValueError,match='unmatched_rates'):
            approach(row)


def test_keep_distant_endpoint_reverse_and_no_headroom_unchanged():
    from candidates.sweep_link import near_budget
    assert near_budget(.06,.11,.2,.38,.08)==.06
    assert near_budget(.06,.11,.2,.38,-.01)==.06
    assert near_budget(.06,.06,.2,.38,.02)==.06
    assert .060<near_budget(.06,.11,.2,.38,.02)<=.078
    assert set(scenarios('link'))<=set(scenarios('near'))
