"""Docker-only comparison of the approach to a stationary hand goal."""
import math
from app.control.ar60 import smoothstep
from candidates.field_glide import FieldPlanner


def linked_budget(lead,gap,closing,travel):
    # Only bridge the shoulder between cruise and precision. Keep the
    # launch, 200 mm boost, last 60 mm and reverse logic unchanged.
    if not .060<gap<.360 or closing<=.10 or abs(travel)>=.002:
        return lead
    weight=(smoothstep((closing-.10)/.12)*smoothstep((gap-.060)/.055)
            *smoothstep((.360-gap)/.075)*smoothstep(1-abs(travel)/.002))
    return lead+weight*max(0.,min(.160,.52*gap)-lead)


class LinkedFieldPlanner(FieldPlanner):
    def sweep_horizon(self,budget,gap,closing,sustained):
        lead=super().sweep_horizon(budget,gap,closing,sustained)
        history=self.history.samples
        if (self.turn_pending or sustained or not history
                or history[-1][0]-history[0][0]<.18 or self.history.age(self.latest)<.50):
            return lead
        travel=max(abs(x-history[-1][1]) for _,x in history)*math.hypot(*self.goal[:2])
        return linked_budget(lead,gap,closing,travel)


class NearFieldPlanner(LinkedFieldPlanner):
    """Use distance to the last acknowledged endpoint, not target_q (servo setpoint)."""
    acknowledged_yaw=None

    def release(self):
        self.acknowledged_yaw=None
        super().release()

    def plan(self,now,stamp,actual,target,rate,*,slot_time=None):
        self._actual=actual
        return super().plan(now,stamp,actual,target,rate,slot_time=slot_time)

    def sweep_horizon(self,budget,gap,closing,sustained):
        base=FieldPlanner.sweep_horizon(self,budget,gap,closing,sustained)
        if self.acknowledged_yaw is None or not .080<gap<.26 or closing<=.10:
            return base
        radius=math.hypot(*self.goal[:2])
        yaw=self.w.heading(self.goal)-self.w.heading(self._xyz(self._actual))
        remaining=math.copysign(radius,yaw)*(self.acknowledged_yaw-self._actual[0])
        return near_budget(base,super().sweep_horizon(budget,gap,closing,sustained),
                           gap,closing,remaining)


def near_budget(base,linked,gap,closing,remaining):
    if remaining<=0 or linked<=base:
        return base
    # Only support an endpoint approaching its final ~150 ms of travel.
    urgency=smoothstep((.010+.16*closing-remaining)/.035)
    return base+min(.018,linked-base)*urgency*smoothstep((.26-gap)/.055)
