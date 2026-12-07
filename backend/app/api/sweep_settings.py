"""Idle-only controls for the shared XR sweep profiles."""

from urllib.parse import urlsplit

from fastapi import HTTPException, Request
from pydantic import BaseModel, ConfigDict, FiniteFloat

from app.control.docker_grasp_session import SWEEP_MOTION_SCALES
from app.robots.base import BackendCommandError


class SweepSettingsUpdate(BaseModel):
    model_config=ConfigDict(extra='forbid', strict=True)
    acceleration_radps2: FiniteFloat
    motion_scale: FiniteFloat
    joint_speed_radps: FiniteFloat | None = None


def install_sweep_settings(app, path, limits, *, ar_tcp_bounds=None):
    def sweep_settings():
        backend = app.state.backend
        accelerations, speeds = limits(backend)
        values = dict(acceleration_radps2=backend.position_arm_sweep_acceleration,
                    joint_speed_radps=backend.position_arm_sweep_joint_speed,
                    motion_scale=backend.position_arm_sweep_scale,
                    available_accelerations=accelerations, available_scales=SWEEP_MOTION_SCALES,
                    available_joint_speeds=speeds)
        if ar_tcp_bounds is not None:
            values['ar_tcp_bounds'] = ar_tcp_bounds
        return values

    @app.get(path)
    async def get_sweep_settings():
        return sweep_settings()

    @app.put(path)
    async def put_sweep_settings(update:SweepSettingsUpdate,request:Request):
        origin=urlsplit(request.headers.get('origin',''))
        if origin.scheme not in ('http','https') or origin.netloc!=request.url.netloc:
            raise HTTPException(403,'sweep_settings_origin')
        view=sweep_settings()
        if update.acceleration_radps2 not in view['available_accelerations']:
            raise HTTPException(422,'sweep_acceleration_unavailable')
        if update.motion_scale not in view['available_scales']:
            raise HTTPException(422,'sweep_motion_scale_unavailable')
        if update.joint_speed_radps is not None and update.joint_speed_radps not in view['available_joint_speeds']:
            raise HTTPException(422,'sweep_joint_speed_unavailable')
        control=app.state.control
        backend=app.state.backend
        owner=app.state.teleop_owner
        generation=control.control_generation
        session=control.finite_position_session

        def require_idle_control():
            if (owner is None or app.state.teleop_owner is not owner
                or control.finite_position_session is not session
                or control._fault or backend._latched_fault or backend.position_busy
                or control._recovery_lock.locked() or control._stop_unverified
                or control._pending_stop_completion or control._explicit_gripper_current is not None
                or backend._motion_calls.unknown_methods or backend._snapshot_calls.unknown_methods
                or session is not None and (control.control_generation!=generation
                    or session.busy or not session.gate.released)):
                raise HTTPException(409,'sweep_settings_control_busy')

        def fresh(sample):
            # This is an idle settings update, not a motion write lease.
            # Use completion of the owned observation, including its idle/rate checks.
            return sample is not None and 0<=backend._clock()-sample.read_completed_ns<200_000_000

        require_idle_control()
        sample=backend._snapshot
        if not fresh(sample):
            # Idle page polling is intentionally slower than the settings check.
            # Refresh once through the owned observer, then recheck the owner and lease.
            try:
                await backend.get_state()
            except BackendCommandError as exc:
                raise HTTPException(409,'sweep_settings_idle_read_failed') from exc
            require_idle_control()
            sample=backend._snapshot
        if (not fresh(sample) or sample.robot_state.value!='IDLE'
                or sample.estop or sample.running_motion is not None
                or any(abs(x)>.002 for rates in (sample.actual_qd,sample.target_qd) for x in rates)):
            raise HTTPException(409,'sweep_settings_require_idle')
        joint_speed = (backend.position_arm_sweep_joint_speed if update.joint_speed_radps is None
                       else update.joint_speed_radps)
        if session is not None:
            session.configure_sweep(update.acceleration_radps2,update.motion_scale,joint_speed)
        backend.position_arm_sweep_acceleration=update.acceleration_radps2
        backend.position_arm_sweep_joint_speed=joint_speed
        backend.position_arm_sweep_scale=update.motion_scale
        return sweep_settings()
