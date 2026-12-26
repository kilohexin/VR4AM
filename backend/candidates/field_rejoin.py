"""Lifetime of one approved V1.1 SDK connection, independent of its web tabs."""
import asyncio
import os
import secrets
import threading
from starlette.websockets import WebSocketDisconnected, WebSocketState


COOKIE = '__Host-vr4arm-run'
POLICY = 'same_browser_after_verified_disconnect'


def closed_transport(ws, exc):
    """A late UI acknowledgement is not a failed device command."""
    return (isinstance(exc, WebSocketDisconnected)
            and WebSocketState.DISCONNECTED in (ws.client_state, ws.application_state))


def settled(control, window):
    """Never clear a fault or infer physical rest from a socket closing."""
    a = control.backend
    return bool(
        control.mode.value == 'DISCONNECTED' and control.latest.snapshot() is None
        and control.finite_position_session is None and control.last_target is None
        and control._preparation_unlock is None and not control._recovery_lock.locked()
        and not control._disconnecting and not control._fault and not control._loop_failed
        and not control._stop_unverified and not control._pending_stop_completion
        and not control._shutdown_started and control._explicit_gripper_current is None
        and not a._latched_fault and not a.position_busy and not a._disconnecting
        and not a._motion_calls.unknown_methods and not a._snapshot_calls.unknown_methods
        and not a._snapshot_calls.closed and not a._snapshot_calls.active
        and not a._motion_accepted and not a._motion_write_stop_required
        and not a._pump.fault and not window.write_failed
        and window.native_entries['connect'] == 1
        and a.real_sweep_idle_after_confirmed_stop())


class OperatorRun(asyncio.Event):
    """Set ends the run permanently. All owner changes use teleop_owner_lock."""
    def __init__(self, window):
        super().__init__()
        self.window = window
        self._token = None
        self.releases = 0
        self.failed = False
        self._closing = None

    def begin_close(self):
        self._closing = asyncio.Event()

    async def wait_previous(self, ws):
        # Only the operator's explicit click may wait out a short handoff.
        # Never displace a connected owner or extend any device deadline.
        closing = self._closing
        if closing is not None and self.allows_browser(ws):
            try:
                await asyncio.wait_for(closing.wait(), timeout=4)
            except TimeoutError:
                pass  # The existing lock still rejects an occupied session.

    def allows_browser(self, request):
        token = request.cookies.get(COOKIE, '')
        return (not self.is_set() and self._token is not None and token.isascii()
                and secrets.compare_digest(self._token, token))

    async def accept_browser(self, ws, control):
        if self.is_set():
            return False
        if self._token is not None:
            if not self.allows_browser(ws):
                return False
            if not settled(control, self.window):
                self.failed = True
                self.set()
                return False
            await ws.accept()
        else:
            token = secrets.token_urlsafe(32)
            header = f'{COOKIE}={token}; Path=/; HttpOnly; Secure; SameSite=Strict'
            await ws.accept(headers=[(b'set-cookie', header.encode('ascii'))])
            self._token = token
        return True

    def finish_owner(self, control, session_error, cleanup_error):
        self.releases += 1
        try:
            if (session_error is not None or cleanup_error is not None
                    or not settled(control, self.window)):
                self.failed = True
                self.set()
                return
            # The adapter, command budgets, stop episode and control generation
            # survive. Only the page's old sequence namespace is discarded.
            control._last_frame_id = None
        except BaseException:
            self.failed = True
            self.set()
            raise
        finally:
            if self._closing is not None:
                self._closing.set()
                self._closing = None


def watch_console(run, fd=0):
    """One blocking pipe read outside the event loop. EOF also covers launcher loss."""
    loop = asyncio.get_running_loop()

    def wait_for_close():
        try:
            os.read(fd, 1)
        finally:
            if not loop.is_closed():
                loop.call_soon_threadsafe(run.set)

    threading.Thread(target=wait_for_close, name='operator-console', daemon=True).start()
