"""Pure feedback-based sweep horizon. Only the isolated Docker candidate imports this."""
from app.control.ar60 import smoothstep


def cruise_lead(lead, gap, closing, sustained):
    """Keep the acceleration budget, then spend less on each rolling update.

    closing is signed along the intended motion. Distances are in metres.
    Never use the extra reach near the goal or during a turn.
    """
    if closing <= 0 or gap <= .430 or lead < .160 or not sustained:
        return lead
    return min(lead, .200 - .032 * smoothstep((closing-.510)/.075))
