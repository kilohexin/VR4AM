"""Offline AR60 planner experiments. No client, controller, or live entry point."""
from dataclasses import dataclass
import math


@dataclass
class _Excursion:
    direction: int = 0
    extreme: float = 0.

    def step(self, value, scale):
        """Signed movement from the turning point, once per confirmed reversal."""
        travel = (value - self.extreme) * scale
        if not self.direction:
            if abs(travel) >= .010:
                self.direction = 1 if travel > 0 else -1
                self.extreme = value
        elif self.direction * travel > 0:
            self.extreme = value
        elif self.direction * travel <= -.010:
            self.direction *= -1
            delta = value - self.extreme
            self.extreme = value
            return delta
        return 0.


def polar(w, p):
    return w.heading(p), math.hypot(*p[:2]), p[2]


class GripEndpoint:
    """One instance per grip. Feed scaled relative sweep once per fresh input.

    Only remap an axis if a turn is confirmed while the arm still owes motion
    in the old direction. An unchanged hand must continue chasing its goal.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.axes = [_Excursion() for _ in range(3)]
        self.last = (0., 0., 0.)
        self.rebased = ()

    def advance(self, workspace, actual, previous_goal, hand):
        if len(hand) != 3 or not all(map(math.isfinite, hand)):
            raise ValueError("invalid_sweep")
        goal = workspace.advance(previous_goal, self.last, hand)
        self.last = tuple(hand)
        here = polar(workspace, actual)
        delta = [a-b for a, b in zip(polar(workspace, goal), here, strict=True)]
        changed = []
        for i, axis in enumerate(self.axes):
            scale = here[1] if i == 0 else 1.
            turn = axis.step(hand[i], scale)
            if turn * delta[i] < 0:
                # Do not add an artificial step at the threshold. Begin at the
                # measured axis, retaining only travel beyond the dead band.
                delta[i] = turn - math.copysign(.010 / scale, turn)
                changed.append(i)
        self.rebased = tuple(changed)
        if not changed:
            return goal
        # Always project the rebased target through the same site workspace.
        return workspace.advance(actual, (0., 0., 0.), delta)


def sweep_arc(gap, cap, *, held, reversing=False):
    """Single-axis simulator trial. Distances are signed arc lengths in metres.

    The 100/200 mm experiments only apply outside the original taper. This
    calculation is not a joint/path approval, or a stop-distance prediction.
    """
    from app.control.ar60 import smoothstep
    from app.control.ar60_smooth import distance_budget

    if not held:
        return None
    if cap not in (.060, .100, .200) or not math.isfinite(gap):
        raise ValueError("invalid_simulation_lead")
    distance = abs(gap)
    budget = distance_budget(distance)
    if reversing:
        budget = min(budget, .018)
    elif distance > .130:
        budget += (cap - .060) * smoothstep((distance - .130) / .230)
    return math.copysign(min(distance, budget), gap)
