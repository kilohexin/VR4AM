"""Alignment checks for phase-dependent turn and release metrics."""
import pytest

from candidates.staged_report import aligned_turn, validate_activation


def test_interpolate_at_turn_even_when_the_nearest_sample_is_after_it():
    samples = [[.48,.48,.8],[.51,.54,.7],[.66,.7,0.],[.69,.68,-.1]]
    # Yaw interpolates to .52 at reversal. The robot then goes another .18 rad.
    assert aligned_turn(samples,.4,.50,1.4)==pytest.approx(72.)
    assert aligned_turn([[t,-q,-v] for t,q,v in samples],.4,.50,1.4,-1)==pytest.approx(72.)


def test_no_200mm_claim_based_only_on_a_planned_or_unqualified_goal():
    proposal=dict(lead=.2,closing=.52,gap=.61,joints=[.8])
    decision=dict(sustained=True,stage_age=.72)
    packet=[.708,.8,1.55,.61,9,.2,.198]
    row=dict(plans=[[.70,6.,proposal]],decisions=[decision],writes=[])
    assert validate_activation(row)==0
    row['writes']=[packet]
    assert validate_activation(row)==1
    for field,invalid in [('sustained',False),('stage_age',.25)]:
        with pytest.raises(ValueError,match='unqualified'):
            validate_activation(dict(row,decisions=[{**decision,field:invalid}]))
    for field,invalid in [('closing',.15),('gap',.48)]:
        changed={**proposal,field:invalid}
        sent=packet.copy()
        sent[3]=changed['gap']
        with pytest.raises(ValueError,match='unqualified'):
            validate_activation(dict(row,plans=[[.70,6.,changed]],writes=[sent]))
    with pytest.raises(ValueError,match='unmatched'):
        validate_activation(dict(row,writes=[[.89,*packet[1:]]]))
