"""V1.1 only. No SDK queries, clock renewal or grant of actuator authority."""


def waiting_for_second_a(control, received, age_ms):
    """Keep only the first click. prepare() still requires a fresh neutral frame."""
    grant = control._preparation_unlock
    a = control.backend
    return bool(grant and getattr(a, 'ar60_enabled', False) and age_ms < 200
                and received.frame.session_id.startswith('quest-')
                and not control._recovery_episode_changed(grant[0])
                and grant[1:] == (control.latest.grip_release_count, control.latest.return_interruptions)
                and received.frame.tracking_valid and received.frame.visibility == 'visible'
                and not received.frame.right.grip and control.machine.mode.value == 'READY'
                and control._position_idle_deadline_rebase()
                and (locked_before_first_action(control, waiting=True)
                     or a.real_sweep_idle_after_confirmed_stop()))


def locked_before_first_action(control, *, waiting=False):
    a = control.backend
    if (getattr(a, 'ar60_enabled', False) is not True
            or not getattr(a, 'position_real_continuous_sweep', False)
            or (not waiting and control._preparation_unlock is not None)
            or control._explicit_gripper_current is not None
            or control._shutdown_started or control._disconnecting or control._loop_failed
            or not control._position_idle_deadline_rebase()
            or a._disconnecting or a._stop_transaction is not None
            or a._stop_lock.locked() or a._pump.has_pending or not a.web_idle_close_safe()):
        return False

    # web_idle_close_safe covers movej and claw, but towardj and movel can
    # enter via the native window. Require a complete read-only history too.
    window = getattr(a._client.native, 'window', None)
    native = getattr(window, 'native_entries', None)
    budget = getattr(window, 'entries', None)
    reads = getattr(window, 'READS', None)
    sample = a._snapshot
    return (getattr(window, 'write_failed', None) is False
            and isinstance(native, dict) and native.get('connect') == 1
            and isinstance(budget, dict) and budget.get('connect') == 1
            and isinstance(reads, frozenset)
            and all(k == 'connect' or k in reads for k, v in native.items() if v)
            # WebWindow charges both the method name and aggregate reads.
            and all(k in ('connect', 'reads') or k in reads for k, v in budget.items() if v)
            and sample.estop is None and sample.raw_running_motion in (None, 0)
            and all(abs(v) <= .02 for v in sample.actual_qd))
