"""V1.1 release candidate. No SDK calls or writes from these helpers."""
import math


def transverse_pending(sample, previous):
    # A yaw-only replacement copies measured J2..6. If those joints still
    # owe part of a mixed waypoint this would order them back mid-flight.
    if previous is None:
        return False
    if (getattr(sample,'motion_state',None)=='FINISHED'
            and getattr(sample,'running_motion',None) is None
            and all(abs(x)<.002 for v in (sample.actual_qd,sample.target_qd) for x in v)
            and all(abs(x-y)<.005 for x,y in zip(sample.actual_q,sample.target_q,strict=True))):
        return False
    for vector in (sample.actual_q, sample.target_q):
        if any(abs(x-y)>.005 for x,y in zip(vector[1:],previous[1:],strict=True)):
            return True
    return any(abs(x)>.04 for v in (sample.actual_qd,sample.target_qd) for x in v[1:])


class TransitionGuard:
    _transition_goal=None

    def offer(self,item):
        new=self.gate.released
        super().offer(item)
        if new or self.gate.released:
            self._transition_goal=None

    def defer_transfer(self,sample):
        if self._transition_goal is None or self.aim_kind not in ('pivot','glide'):
            return False
        if not transverse_pending(sample,self._transition_goal):
            self._transition_goal=None
            return False
        return True

    def tracking_lead(self,workspace,goal,actual):
        lead=super().tracking_lead(workspace,goal,actual)
        if self._arc and self._glide is not None and self._glide.endpoint.retreating:
            return min(lead,.018)
        return lead


def claw_readout(adapter,now):
    # Never use pre-write feedback to confirm a later request. A hold flag
    # comes from the controller and is not a force or load measurement.
    snap=getattr(adapter,'_snapshot',None)
    ack=getattr(adapter,'_rc_claw_ack',None)
    data=dict(claw_hold_on=None,claw_sample_age_ms=None,claw_target=ack[1] if ack else None)
    if (snap is None or getattr(snap,'claw_amplitude_percent',None) is None
            or not math.isfinite(snap.claw_amplitude_percent)
            or getattr(adapter,'_rc_claw_pending',False) or now<snap.captured_ns
            or (ack and snap.claw_request_id!=ack[0])):
        return data
    data['claw_sample_age_ms']=(now-snap.captured_ns)/1e6
    if data['claw_sample_age_ms']<100 and type(snap.claw_hold_on) is bool:
        data['claw_hold_on']=snap.claw_hold_on
    return data
