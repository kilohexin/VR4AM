"""V1.1 pure planning extensions. No I/O, timing or SDK changes."""
from candidates.chase200 import SpatialChase
from app.control.ar60 import smoothstep


def terminal_limit(lead, gap, closing):
    # Replace the sharp fall onto the 60 mm plateau with a continuous ramp.
    # Only blend within the approach window of an established large sweep.
    if closing <= 0 or not .065 < gap < .400:
        return lead
    weight = smoothstep((gap-.065)/.065)*smoothstep((.400-gap)/.065)
    ramp = .040+.120*smoothstep((gap-.050)/.380)
    return min(gap, lead+(ramp-lead)*weight)


def still_current(planned, latest, prior, radius):
    # Suppress a superseded command at SDK entry on a new counter-movement.
    for i, length in enumerate((radius,1.,1.)):
        change=(latest[i]-planned[i])*length
        if abs(change)>=.006 and (planned[i]-prior[i])*change < 0:
            return False
    return True


class ApproachChase(SpatialChase):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,profile='glide',**kwargs)

    def release(self):
        super().release()
        self.cruised=False

    def sweep_horizon(self,budget,gap,closing,sustained):
        if self.turn_pending or closing<=0:
            self.cruised=False
        if sustained and closing>.4 and gap>.48:
            self.cruised=True
        if gap<.065:
            self.cruised=False
        return terminal_limit(budget,gap,closing) if self.cruised else budget
