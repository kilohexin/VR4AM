"""Offline velocity-dependent rolling horizon for the glide yaw profile."""
import math
from app.control.ar60 import smoothstep
from candidates.chase200 import SpatialChase, SLOT


def speed_horizon(lead, closing, radius, acceleration):
    """Keep the boost until cruise. No estimate here is a stopping guarantee."""
    if not all(math.isfinite(x) for x in (lead,closing,radius,acceleration)) or min(radius,acceleration)<=0:
        raise ValueError("invalid_brake_inputs")
    # One original period, modest read/dispatch reserve, plus J1 braking
    # distance along the arc. Only trim an existing glide offer.
    reserve=closing*(SLOT+.03)+closing**2/(2*radius*acceleration)
    trim=smoothstep((closing-.520)/.055)
    return lead-trim*max(0.,lead-max(.126,reserve))


class BrakeChase(SpatialChase):
    def __init__(self,*args,acceleration=9.,**kwargs):
        super().__init__(*args,profile="glide",**kwargs)
        self.acceleration=acceleration

    def sweep_horizon(self,budget,gap,closing,sustained):
        return speed_horizon(budget,closing,math.hypot(*self.goal[:2]),self.acceleration)


def cruise_horizon(lead, closing, radius, acceleration):
    """Avoid a velocity cliff at boost exit. Bound the cut to 22 mm."""
    if not all(math.isfinite(x) for x in (lead,closing,radius,acceleration)) or min(radius,acceleration)<=0:
        raise ValueError("invalid_cruise_inputs")
    if closing<=0 or lead<=.150:
        return lead
    reserve=closing*(SLOT+.03)+closing**2/(2*radius*acceleration)
    trim=.022*smoothstep((closing-.485)/.075)
    return min(lead,max(.150,reserve,lead-trim))


class CruiseChase(BrakeChase):
    def sweep_horizon(self,budget,gap,closing,sustained):
        return cruise_horizon(budget,closing,math.hypot(*self.goal[:2]),self.acceleration)


def sprint_horizon(lead, closing, radius, acceleration):
    """Keep full boost longer and give back at most 14 mm in cruise."""
    soft=cruise_horizon(lead,closing,radius,acceleration)
    return max(soft,lead-.014*smoothstep((closing-.520)/.060))


class SprintChase(BrakeChase):
    def sweep_horizon(self,budget,gap,closing,sustained):
        return sprint_horizon(budget,closing,math.hypot(*self.goal[:2]),self.acceleration)
