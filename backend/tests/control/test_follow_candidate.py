"""Exercise a candidate against the original motion geometry, without a robot."""
import math
import pytest

from tests.control.test_ar60_smooth import setup


def polar(w, p):
    return w.heading(p), math.hypot(*p[:2]), p[2]


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("axis", [0, 1, 2])
def test_direction_change_drops_only_the_reversed_debt(axis, sign):
    from candidates.follow import GripEndpoint
    _, _, w, k, _ = setup()
    p = k.actual_tcp.p
    control = GripEndpoint()
    other = (axis + 1) % 3
    hand = [0., 0., 0.]
    unit = 1 / math.hypot(*p[:2]) if axis == 0 else 1.
    goal = p
    for index, excursion in enumerate([0., .03, .06, .10, .097, .092, .082, .077, .075, .075, .075]):
        hand[axis] = sign * unit * excursion
        hand[other] = .003 * index
        goal = control.advance(w, p, goal, tuple(hand))
        assert w.contains_feedback(goal)
        if index == 4:  # 3 mm of hand tremor must not erase 100 mm of travel
            assert (polar(w, goal)[axis]-polar(w, p)[axis])*sign > .09 * unit
        if index >= 6:
            assert (polar(w, goal)[axis]-polar(w, p)[axis])*sign <= 1e-8
    assert polar(w, goal)[other]-polar(w, p)[other] == pytest.approx(.030)
    assert (polar(w, goal)[axis]-polar(w, p)[axis])*sign < -.004 * unit


def test_hold_release_regrip_and_normal_return():
    from candidates.follow import GripEndpoint
    _, _, w, k, _ = setup()
    p = k.actual_tcp.p
    control = GripEndpoint()
    h0 = (0., 0., 0.)
    h1 = (.31, .03, -.07)
    g = control.advance(w, p, p, h0)
    for _ in range(50):
        g = control.advance(w, p, g, h1)
        assert g == pytest.approx(w.advance(p, h0, h1))
    # Moving back when already caught up must not overshoot or rebase twice.
    h2 = (.24, .03, -.07)
    new = control.advance(w, g, g, h2)
    assert new == pytest.approx(w.advance(g, h1, h2))
    control.reset()
    assert control.advance(w, new, new, h0) == pytest.approx(new)
    assert control.advance(w, new, new, h1) == pytest.approx(w.advance(new, h0, h1))


def test_boundary_no_accumulation_or_jump():
    from candidates.follow import GripEndpoint
    _, _, w, k, _ = setup()
    p = k.actual_tcp.p
    control = GripEndpoint()
    goal = p
    for angle in (0., .2, .5, .8, 1., 1.2):
        goal = control.advance(w, p, goal, (angle, 0., 0.))
        assert w.contains_feedback(goal)
        p = goal
    assert w.at_limit(goal)
    retreat = control.advance(w, p, goal, (1.15, 0., .02))
    assert w.heading(retreat) < w.heading(goal)
    assert retreat[2] == pytest.approx(goal[2]+.02)


@pytest.mark.parametrize("limit", [.060, .100, .200])
def test_long_sweep_tapers_no_overshoot_and_release(limit):
    from candidates.follow import sweep_arc
    samples = [sweep_arc(i/1000, limit, held=True) for i in range(601)]
    assert all(0 <= a <= min(i/1000, limit) for i, a in enumerate(samples))
    assert samples[-1] == limit
    assert samples == sorted(samples)
    assert samples[100] <= .060
    assert sweep_arc(.4, limit, held=False) is None
    assert sweep_arc(-.4, limit, held=True) == -samples[400]
    assert sweep_arc(.4, limit, held=True, reversing=True) <= .018
    with pytest.raises(ValueError):
        sweep_arc(.4, .300, held=True)

def test_recorded_turn_during_braking_cannot_retarget_old_heading():
    from candidates.follow import GripEndpoint
    s, offer, w, k, _ = setup()
    base = k.actual_tcp.p
    endpoint = GripEndpoint()
    goal = base
    # Large lag. The hand changes sign, then continues more slowly after braking.
    values = [0., -.05, -.10, -.15, -.20, -.25, -.30, -.35, -.36,
              -.35, -.335, -.32, -.31, -.305, -.30, -.297, -.295, -.294, -.294]
    prev = base
    for i, turn in enumerate(values):
        hand = (turn, .002*i, .001*i)
        offer(i+2, hand)
        goal = endpoint.advance(w, base, goal, hand)
        if i == 9:
            s.brake_ns = s.clock()
            s.brake_point = base
        aim = s.sweep_aim(w, k, goal, prev)
        if i >= 12 and s.aim_kind != 'wait_brake':
            assert w.heading(aim) >= w.heading(base) - 1e-8
            command = s.next_command(w, aim, None, k)
            assert command is not None
            prev, joints = command[0].p, command[1]
            assert joints[0] >= k.actual_q[0] - .001
    assert w.heading(goal) > w.heading(base)
    offer(len(values)+3, None)
    assert s.next_command(w, goal, None, k) is None


def test_no_simulation_acceptance_for_wrong_target(monkeypatch):
    from candidates import docker_sweep as bench
    identity = dict(image_id=bench.IMAGE, target='127.0.0.1',port=13030)
    monkeypatch.setattr(bench, 'verify_local_docker', lambda *args, **kwargs: identity.copy())
    assert bench.check('vr4arm-offline-grip-test') == identity
    for key, value in [('image_id','other'), ('target','not-loopback'), ('port',3030)]:
        with monkeypatch.context() as m:
            m.setitem(identity, key, value)
            with pytest.raises(ValueError, match='isolated_docker_required'):
                bench.check('vr4arm-offline-grip-test')


def test_no_claim_when_data_missing_or_release_has_late_write():
    from candidates.sweep_results import metrics
    with pytest.raises(ValueError, match='missing_receipt'):
        metrics(dict(complete=False))
    with pytest.raises(ValueError, match='post_release'):
        metrics(dict(complete=True, writes=[[.7, .2]], release=.7, radius=.5, samples=[]))
