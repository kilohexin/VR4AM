import pytest
from candidates.v11_brake import speed_horizon
from candidates.chase_trials import scenarios, profiles_for


def test_keep_launch_and_trim_cruise_without_opening_at_rest():
    assert speed_horizon(.2,.52,.40,9)==.2
    assert speed_horizon(.2,.30,.4,9)==.2
    assert speed_horizon(.20,.20,.4,9)==.2
    assert speed_horizon(.20,-.55,.4,9)==.2
    assert speed_horizon(.05,.59,.4,9)==.05
    assert .11<speed_horizon(.2,.60,.4,9)<.14
    assert speed_horizon(.2,.60,.4,5)>speed_horizon(.2,.60,.4,9)
    with pytest.raises(ValueError):
        speed_horizon(.2,.6,.4,0)


def test_mirrored_inputs_share_original_waveforms():
    assert profiles_for('brake')==('glide','brake')
    assert set(scenarios('brake'))<=set(scenarios('glide'))
    assert len({s.end for s in scenarios('brake') if s.case=='peak_release'})>=3


def test_soft_variant_never_extends_goal_or_changes_reverse():
    from candidates.v11_brake import cruise_horizon
    for mm in range(1,201):
        lead=mm/1000
        for v in (-.60,0,.44,.51,.56,.60):
            x=cruise_horizon(lead,v,.40,9.)
            assert lead-.022001<=x<=lead
            if v<=.485 or mm<=150:
                assert x==lead
    assert cruise_horizon(.2,.60,.40,9.)==pytest.approx(.178)
    assert scenarios('cruise')==scenarios('brake')


def test_sprint_leaves_full_boost_and_keeps_the_reversal():
    from candidates.v11_brake import sprint_horizon
    assert profiles_for('sprint')==('glide','sprint')
    assert scenarios('sprint')==scenarios('brake')
    assert sprint_horizon(.2,.52,.4,9.)==.2
    assert sprint_horizon(.2,.58,.4,9.)==pytest.approx(.186)
    assert sprint_horizon(.2,-.59,.4,9.)==.2
    assert sprint_horizon(.018,.59,.4,9.)==.018
