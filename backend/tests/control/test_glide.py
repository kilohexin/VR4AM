"""Independent high-speed sweep variant, no client or live configuration."""
import pytest

from candidates.chase_trials import scenarios, profiles_for


def test_repeat_coast_grid_unchanged_with_new_comparison():
    assert profiles_for('glide')==('medium','glide')
    assert scenarios('glide')==scenarios('coast')


def test_glide_keeps_launch_cap_and_does_not_extend_when_hand_stops():
    from candidates.glide import sweep_limit
    assert sweep_limit(.057,.11,0.,.1,False)==.057
    assert sweep_limit(.120,.33,.130,.32,True)>.120
    assert sweep_limit(.120,.33,.130,.32,False)==.120
    assert sweep_limit(.200,.61,.49,.6,True)==pytest.approx(.2)
    assert .17<sweep_limit(.200,.68,.60,.8,True)<.19
    assert sweep_limit(.160,.61,.6,.98,False)==.160
    assert sweep_limit(.025,.044,.20,2.,False)==.025
    for gap in (.11,.2,.31,.41,.60):
        assert sweep_limit(.018,gap,-.6,.9,True)==.018


@pytest.mark.parametrize('sign',[-1,1])
def test_turn_never_pushes_farther_than_hand_and_clears_when_regripped(sign):
    from candidates.glide import TurnAnchor
    a=TurnAnchor()
    assert a.limit(.018,sign*.70,sign*.42,.4,True)==.018
    # Motion has continued opposite the desired direction. Keep the next
    # point on or beyond the first reverse waypoint if reachable.
    assert a.limit(.04,sign*.81,sign*.32,.4,False)==pytest.approx(.068)
    assert .012==pytest.approx(a.limit(.012,sign*.60,sign*.57,.4,False))
    assert a.limit(.05,sign*.35,sign*.95,.4,False)==.05
    a=TurnAnchor()
    assert a.limit(.05,sign*.35,sign*.10,.4,False)==.05
