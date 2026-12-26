"""Pure offline limits for the staged Grip trial; no service or transport."""
from collections import deque
import math

from app.control.ar60 import smoothstep
from app.control.ar60_smooth import distance_budget


class SweepHistory:
    """Track motion of the projected endpoint so pushing a limit earns no boost."""
    def __init__(self):
        self.samples = deque()
        self.started = None

    def observe(self, t, yaw, radius, turn):
        if turn:
            self.samples.clear()
            self.started = None
        if self.samples and self.started is None:
            then, prev = self.samples[-1]
            if abs(yaw-prev)*radius > .0001:
                self.started = then
        self.samples.append((t,yaw))
        while len(self.samples)>1 and self.samples[1][0] <= t-.20:
            self.samples.popleft()

    def age(self, now):
        return 0. if self.started is None else now-self.started

    def sustained(self, turn, radius):
        if len(self.samples)<4 or not turn:
            return False
        first, last = self.samples[0], self.samples[-1]
        if last[0]-first[0] < .18:
            return False
        # Check displacement over the whole window and the latest ~60 ms.
        # Any significant opposing increment invalidates the fast stage.
        scale = math.copysign(radius,turn)
        recent = first
        previous = first
        for sample in self.samples:
            if (sample[1]-previous[1])*scale < -.001:
                return False
            if sample[0] <= last[0]-.06:
                recent = sample
            previous = sample
        return all((last[1]-start[1])*scale >= .30*(last[0]-start[0])
                   for start in (first,recent))


def staged_budget(gap, closing, age, sustained):
    """One outstanding geometric lead, in metres. Never schedule on release."""
    if not all(map(math.isfinite,(gap,closing,age))) or gap<0 or age<0:
        raise ValueError('invalid_stage')
    v = max(0.,closing)
    base = min(gap,distance_budget(gap))
    # Keep the near-goal curve. Use projected remaining distance to taper
    # the cruise lead continuously, with less loss in the middle of a sweep.
    predicted = gap - .10*v
    cruise = .100*smoothstep((predicted-.110)/.210)
    launch = (.060 + .045*smoothstep((age-.100)/.130)
              + .055*smoothstep((v-.020)/.310)*smoothstep((age-.100)/.160))
    extra = 0.
    if sustained:
        extra = (.040*smoothstep((age-.340)/.130)*smoothstep((v-.300)/.150)
                 *smoothstep((gap-.500)/.085))
    return min(gap, .200, min(base+cruise,launch)+extra)


def medium_budget(gap, budget):
    """Keep the fast plateau at range but limit commitment on shorter sweeps."""
    return min(budget, .060 + .100*smoothstep((gap-.160)/.270)) if gap < .430 else budget
