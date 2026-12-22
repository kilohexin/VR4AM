import pytest

from scripts.audit_ar60 import audit


def target(ms, generation=1, motion_id=42):
    return dict(kind='real_sweep_towardj_target', generation=generation,
                lead_profile='ar60-spatial-smooth-v1', lead_kind='sweep',
                lead_limit_mm=60, commanded_distance_mm=59.5, motion_id=motion_id,
                started_ns=ms*1_000_000, completed_ns=(ms+10)*1_000_000)


def test_audit_separates_regrip_from_live_dispatch_and_preserves_faults():
    release = dict(kind='finite_position_input', generation=2, event='release')
    zero = dict(release, event='held', relative_sweep=[0., 0., 0.])
    gap = dict(kind='real_sweep_continuous_input_gap', generation=1,
               entered_steps=2, input_age_ms=164, headset_age_ms=1)
    result = audit([target(0), target(205), gap, release, zero, target(720, 2),
                    dict(gap, generation=2, input_age_ms=141, headset_age_ms=141),
                    dict(kind='robot_state_sample', state={'fault':'position_binding_unavailable'})])
    assert result['intervals_over_200_ms'] == 1
    assert result['continuity']['faults'] == ['position_binding_unavailable']
    first, second = result['continuity']['input_gaps']
    assert first['fresh_headset'] and first['resumed_after_regrip']
    assert not second['fresh_headset'] and not second['resumed_after_regrip']


def test_no_receipt_or_no_neutral_regrip_is_not_recovery():
    gap = dict(kind='real_sweep_continuous_input_gap', generation=1,
               entered_steps=0, input_age_ms=112, headset_age_ms=112)
    release = dict(kind='finite_position_input', generation=1, event='release')
    result = audit([gap, release, target(100), gap, release,
                    dict(release, event='held', relative_sweep=[0,0,0]), target(500, motion_id=None)])
    assert not any(g['resumed_after_regrip'] for g in result['continuity']['input_gaps'])
    assert result['unconfirmed'] == 1
    assert audit([dict(kind='sweep_prepare_revoked', frame_age_ms=117)])['attempted'] == 0


def test_foreign_profile_or_oversize_is_not_valid():
    for change in [dict(lead_profile='other'), dict(commanded_distance_mm=61)]:
        with pytest.raises(ValueError):
            audit([dict(target(1), **change)])
