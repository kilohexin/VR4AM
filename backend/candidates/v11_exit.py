"""Docker V1.1. A historical stop receipt cannot establish current rest."""
import asyncio
import math

from app.robots.lebai_adapter import BackendCommandError, _STOP_JOINT_DRIFT_RAD, _STOP_TCP_DRIFT_M, _STOP_SETTLED_STATES


def refresh_required(a):
    old=a._stop_transaction
    return bool(old and old.confirmed and not old.closed and not old.unresolved
                and old.stable_anchor is not None
                and a._clock()-old.stable_anchor.captured_ns>=500_000_000
                and not a._latched_fault and not a._motion_calls.unknown_methods
                and not a._snapshot_calls.unknown_methods and not a._motion_calls.tasks
                and not a._motion_accepted and not a._motion_write_stop_required
                and not a._gripper_active and not a.position_busy and not a._pump.has_pending)


async def refresh_rest(a,diagnostics):
    """Recheck a completed idle epoch under the stop lock, without another write."""
    old=a._stop_transaction
    previous=old.stable_anchor
    old.confirmed=False
    a._preflight_ready=False
    a._pump.invalidate()
    a._reset_pvat_history()
    start=a._clock()
    anchor=None
    diagnostics.update(verification_started_ns=start,verification_deadline_ns=start+a._stop_verification_ns,
                       verification_mode="fresh_idle_only",prior_anchor_ns=previous.captured_ns)
    try:
        while True:
            requested=a._clock()
            sample=await a._read_snapshot(emit_kinematics=False,read_purpose="stop_verification")
            now=a._clock()
            stationary=(a._stop_transaction is old and not old.unresolved and not old.closed
                and not a._latched_fault and not a._motion_calls.unknown_methods
                and not a._snapshot_calls.unknown_methods and not a._motion_calls.tasks
                and not a._motion_accepted and not a._motion_write_stop_required
                and not a._gripper_active and not a.position_busy and not a._pump.has_pending
                and requested<=sample.captured_ns<=now and now-start<a._stop_verification_ns
                and sample.robot_state.value=="IDLE" and sample.estop is None
                and (sample.raw_robot_state.strip().upper() if isinstance(sample.raw_robot_state,str)
                     else sample.raw_robot_state) in _STOP_SETTLED_STATES
                and sample.running_motion is None
                and sample.raw_running_motion in (None,0,previous.raw_running_motion)
                and all(abs(v)<=.02 for rates in (sample.actual_qd,sample.target_qd) for v in rates))
            if anchor is not None:
                stationary=stationary and math.dist(anchor.actual_tcp.p,sample.actual_tcp.p)<=_STOP_TCP_DRIFT_M and all(
                    abs(x-y)<=_STOP_JOINT_DRIFT_RAD for x,y in zip(anchor.actual_q,sample.actual_q,strict=True))
            diagnostics["samples"].append(dict(captured_ns=sample.captured_ns,stationary=stationary,
                                                actual_tcp=sample.actual_tcp.model_dump(mode="json")))
            if not stationary:
                raise BackendCommandError("stop_unverified")
            if anchor is None:
                anchor=sample
            elif sample.captured_ns-anchor.captured_ns>=300_000_000:
                old.verification_started_ns=start
                old.stable_anchor=anchor
                old.stable_since_ns=anchor.captured_ns
                old.confirmed=True
                return
            await a._wait_for_next_stop_sample(requested)
    except BaseException as exc:
        await asyncio.shield(a._fail_unverified_stop(diagnostics=diagnostics,
            from_cancelled_stop=isinstance(exc,asyncio.CancelledError)))
        raise
