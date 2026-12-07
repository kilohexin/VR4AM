"""One offline finite goal at a time; normal release drains, faults stop."""
import asyncio
import math
from app.control.finite_position_gate import PositionGate
from app.control.finite_position_types import PositionView,INPUT_NS,POSITION_PLANNING_BOUNDARIES
from app.robots.base import StopReason


class FinitePositionSession:
    def __init__(self,adapter,binding,*,clock,recorder,authorize):
        self.adapter,self.binding,self.clock,self.recorder,self.authorize=adapter,binding,clock,recorder,authorize
        self.gate=self._new_gate();self.worker=None
        self.phase='ready';self.reason=None;self.motion_id=None;self.closed=False
        self._last_seq=-1;self._session=None;self._rearm=False
        self._blocked_seq=None

    def _new_gate(self):
        continuous=(getattr(self.adapter,'position_policy',None)=='finite_position_docker'
            and getattr(self.adapter,'position_continuous_gestures',False) is True)
        return PositionGate(self.binding,clock=self.clock,diagnostic_limits=not continuous,
            direction_tolerance_rad=math.radians(5) if continuous else 0.)

    @property
    def busy(self):return self.worker is not None

    def offer(self,intent):
        self.authorize()
        if self.closed or self.phase=='fault':raise ValueError('position_session_closed')
        if intent.seq<=self._last_seq or self._session not in (None,intent.session_id):
            raise ValueError('position_input_rejected')
        if (self.phase=='ready' and not self.busy and self.gate.released
                and self.gate.started_ns is not None and intent.kind=='held'):
            # A fresh gesture after release AND known completion starts its
            # own fixed window. Never renew while planning/executing/draining.
            if intent.received_ns<self.gate._last_stamp:raise ValueError('position_input_rejected')
            gate=self._new_gate()
            gate.offer(intent)
            self.gate=gate;self._last_seq=intent.seq;self._session=intent.session_id
            return
        if self.phase=='hold':
            if intent.kind=='release' and not self.adapter.position_busy:
                # Validate a fresh release and retire the held input that hit
                # the boundary. Keeping it would later trip the input watchdog.
                # The binding/model reference remains fixed at preparation.
                gate=self._new_gate();gate.offer(intent)
                self.gate=gate;self._rearm=True;self._last_seq=intent.seq;self._session=intent.session_id;return
            elif self._rearm and not self.busy:
                self.gate=self._new_gate();self.phase='ready';self.reason=None;self._rearm=False
        self.gate.offer(intent);self._last_seq=intent.seq;self._session=intent.session_id
        if intent.kind=='release' and self.adapter.position_busy:self.phase='draining'

    def _monitor(self):
        self.authorize()
        if self.closed or self.gate.reason:raise ValueError('position_session_revoked')
        now=self.clock()
        if self.gate.deadline_ns is not None and now>=self.gate.deadline_ns:
            if not self.busy and self.gate.released:
                self.phase='hold';self._rearm=True;return
            raise ValueError('position_session_expired')
        if not self.gate.released and self.gate.latest is not None:
            if not 0<=now-self.gate.latest.received_ns<INPUT_NS:raise ValueError('position_input_expired')
        if (getattr(self.recorder,'fatal_error',None) is not None
                or getattr(self.recorder,'dropped_normal_events',0)):
            raise ValueError('position_recording_unavailable')

    def _ready_for_step(self):
        return True

    def _require_entry(self,intent):
        self.gate.require_entry(intent)

    async def _plan_step(self,intent,*,authorize):
        return await self.adapter.plan_step(intent,authorize=authorize)

    async def _run_step(self,intent):
        planning=True;marker=None
        try:
            marker=self.adapter.position_planning_marker()
            def entry_authorize():
                self._monitor();self._require_entry(intent)
            plan=await self._plan_step(intent,authorize=entry_authorize)
            planning=False
            def entered():
                entry_authorize();self.gate.mark_entered(intent);self.phase='executing'
            result=await self.adapter.execute_step(plan,before_entry=entry_authorize,
                monitor_authorize=self._monitor,on_entered=entered)
            if self.closed:return  # Keep the original revocation cause during asynchronous cleanup.
            self.motion_id=result.motion_id
            if not result.complete:
                if (not result.entered and not result.remote_unknown
                        and result.reason in ('position_entry_revoked','position_snapshot_expired')):
                    if self.phase!='hold':self.phase='ready';self.reason=result.reason
                else:self.phase='fault';self.reason=result.reason
            else:self.phase='ready';self.reason=None
            await self.recorder.write_event(dict(kind='finite_position_result',complete=result.complete,
                entered=result.entered,remote_unknown=result.remote_unknown,motion_id=result.motion_id,
                reason=result.reason),self.clock())
        except asyncio.CancelledError:raise
        except Exception as error:
            reason=str(error)
            if self.closed:return
            hold=False
            if planning and reason in POSITION_PLANNING_BOUNDARIES:
                try:
                    self._monitor();hold=self.adapter.position_boundary_hold_safe(marker)
                except Exception:pass
            if hold:
                self.phase='hold';self.reason=reason;self._blocked_seq=intent.seq
                try:
                    await self.recorder.write_event(dict(kind='finite_position_boundary_rejected',
                        reason=reason,input_seq=intent.seq,entered=False,
                        zero_motion_write_verified=True,requires_release=True),self.clock())
                    self._monitor()
                except Exception:
                    if not self.closed:
                        self.phase='fault';self.reason=self.adapter._latched_fault or 'position_recording_unavailable'
            elif reason in ('position_entry_revoked','position_snapshot_expired','position_sweep_deadband'):
                if self.phase!='hold':self.phase='ready';self.reason=reason
            else:
                self.phase='fault';self.reason=reason if reason.startswith('position_') else 'position_session_failed'
                if self.adapter.position_busy:await self.adapter.stop(StopReason.FAULT)
        finally:self.gate.finish()

    async def advance(self):
        if self.closed:return
        if self.worker is not None and self.worker.done():
            try:self.worker.result()
            except asyncio.CancelledError:pass
            self.worker=None
        if self.phase=='fault':return
        try:self._monitor()
        except Exception as error:
            self.reason=str(error) if str(error).startswith('position_') else 'position_revoked'
            await self.abort(StopReason.STALE);return
        if self.worker is not None:return
        if self.phase=='hold':return
        if self.gate.exhausted:self.phase='hold';return
        if not self._ready_for_step():return
        intent=self.gate.take_latest()
        if intent is not None:
            self.phase='planning';self.reason=None;self._blocked_seq=None
            self.worker=asyncio.create_task(self._run_step(intent),name='finite-position-step')

    async def abort(self,reason):
        if self.closed:return
        self.closed=True;self.phase='fault';self.reason=self.reason or 'position_aborted'
        self.gate.revoke(self.reason);self.adapter.position_aborted=True
        if self.adapter.position_busy:
            try:await self.adapter.stop(reason)
            except BaseException:self.reason='stop_unverified'
        if self.worker is not None and not self.worker.done():
            self.worker.cancel()
            await asyncio.wait({self.worker},timeout=.5)
        if self.adapter._latched_fault:self.reason=self.adapter._latched_fault

    def view(self):
        return PositionView(self.phase,self.binding.generation,self.gate.entered_steps,self.motion_id,self.reason,
            blocked_input_seq=self._blocked_seq if self.phase=='hold' else None)
