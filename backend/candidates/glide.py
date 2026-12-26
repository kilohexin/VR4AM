"""Offline sweep trial: keep launch momentum and anchor a confirmed reversal."""
import math

from app.control.ar60 import smoothstep


def sweep_limit(lead,gap,closing,age,sustained):
    if closing<=0 or gap<.18:
        return lead
    # Use existing launch headroom earlier when both direction and movement
    # are already established. Leave the first short steps alone.
    if sustained:
        advance=(smoothstep((age-.20)/.10)*smoothstep((closing-.035)/.08)
                 *smoothstep((gap-.22)/.115))
        lead+=max(0.,.160-lead)*advance
    # While still catching up, ease into the near-field taper slightly later.
    # This cannot initiate acceleration at rest or reopen 200 mm on a hold.
    moving=smoothstep((closing-.405)/.1)
    carry=.060+.100*smoothstep((gap-.185)/.19)
    lead+=max(0.,carry-lead)*moving
    return min(gap,lead,.200-.022*smoothstep((closing-.520)/.075))


class TurnAnchor:
    """Use an absolute sweep waypoint while momentum carries J1 the wrong way.

    Confined to pure yaw after a confirmed rebase. An infeasible anchor is
    clipped to the latest hand goal and a 160 mm budget, never queued.
    """
    def __init__(self):
        self.heading=None
        self.direction=0.

    def limit(self,lead,here,goal,radius,turn):
        direction=math.copysign(1.,goal-here)
        if turn:
            self.direction=direction
        elif direction!=self.direction or self.heading is None:
            self.__init__()
            return lead
        else:
            # Move the anchor back slightly to avoid repeating the same goal.
            offset=(self.heading-here)*direction*radius+.006
            lead=min(abs(goal-here)*radius,.160,max(lead,offset))
        self.heading=here+direction*lead/radius
        return lead
