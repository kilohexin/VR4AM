"""Docker-only experiment, bounded smoothing of consecutive accepted J1 endpoints."""
import math
from candidates.field_glide import FieldPlanner,SITE_J1_CAP
from app.control.ar60 import smoothstep


def stride(lead,gap,previous,advance,dt,elapsed):
    """All distances in metres, previous = remaining forward travel."""
    delta=lead-previous
    if (not .080<gap<.350 or not .08<=dt<=.15 or not .08<=elapsed<=.15
            or min(delta,previous,advance)<=0 or lead>.160):
        return lead
    change=.50*(advance*elapsed/dt-delta)
    weight=smoothstep((gap-.080)/.055)*smoothstep((.350-gap)/.060)
    return min(.160,gap,lead+weight*max(-min(.006,.45*delta),min(.006,change)))


class StridePlanner(FieldPlanner):
    def release(self):
        self.accepted=[]
        super().release()

    def acknowledge(self,slot,joint):
        self.accepted=(self.accepted+[(slot,joint)])[-2:]

    def plan(self,now,stamp,actual,target,rate,*,slot_time=None):
        self._actual=actual
        self._slot=now if slot_time is None else slot_time
        self.adjustment=0.
        if self.turn_pending:
            self.accepted.clear()
        return super().plan(now,stamp,actual,target,rate,slot_time=slot_time)

    def sweep_horizon(self,budget,gap,closing,sustained):
        lead=super().sweep_horizon(budget,gap,closing,sustained)
        if (len(self.accepted)!=2 or self.turn_pending or closing<=.10 or
                self._slot<self.brake_until or not .080<gap<.350):
            return lead
        p=self._xyz(self._actual)
        radius=math.hypot(*p[:2])
        if lead>=radius*SITE_J1_CAP:
            return lead
        direction=math.copysign(radius,self.w.heading(self.goal)-self.w.heading(p))
        if any((right[1]-left[1])*direction<-.0001
               for left,right in zip(self.history.samples,list(self.history.samples)[1:])):
            return lead
        (a,x),(b,y)=self.accepted
        adjusted=stride(lead,gap,(y-self._actual[0])*direction,(y-x)*direction,b-a,self._slot-b)
        result=min(adjusted,radius*SITE_J1_CAP)
        self.adjustment=result-lead
        return result
