"""Only the isolated simulator experiment imports this planner."""
import math

from candidates.chase200 import MAX_LEAD, SLOT
from candidates.docker_direct_compare import DirectYaw


from candidates.direct_follow import TurnBrakeYaw


class BrakeYaw(TurnBrakeYaw):
    """Experimental rolling horizon; retained solely for the negative control."""

    def waypoint(self,delta,r,v):
        closing=v*math.copysign(1.,delta)
        if closing<=0:
            return delta
        braking_angle=closing**2/(2*self.acceleration)
        if self.endpoint.retreating:
            # The hand turned back but its endpoint still lies ahead.
            # Keep a short braking waypoint in the direction of travel.
            return super().waypoint(delta,r,v)
        # Bound commitment by a rolling horizon. This is a pacing heuristic,
        # not a claim about physical stopping distance.
        horizon=r*(closing*2*SLOT+braking_angle)
        lead=min(MAX_LEAD,max(.160,horizon))
        return math.copysign(min(abs(delta),lead/r),delta)
