"""Field-only tool controls. All writes still go through the guarded session."""
import math

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from app.control.docker_grasp_session import ARRIVAL_M, ARRIVAL_RAD, WRIST_LEAD_RAD
from app.control.finite_position_types import INPUT_NS
from app.control.real_arm_sweep import RealTowardJSweepSession
from app.robots.finite_position_plan import angle
from app.schemas.messages import Pose


class FieldTools:
    validated_field_turn = True
    _wrist_anchor = None
    _grasp_switch_feedback = None

    def _trigger_state(self):
        beat = self.heartbeat()
        if beat is None or not 0 <= self.clock() - beat.received_ns < INPUT_NS:
            return None
        frame = beat.frame
        if (not frame.tracking_valid or frame.visibility != 'visible' or frame.right.grip
                or self.headset_session not in (None, frame.session_id)):
            return None
        right, left = frame.right.trigger, getattr(frame, 'left_trigger', 0.)
        if left is None or any(not (value < .2 or value >= .65) for value in (right, left)):
            return None
        return right >= .65, left >= .65

    def _trigger_held(self):
        return self._trigger_state() in ((True, False), (False, True))

    def _tool_controls_neutral(self):
        return self._trigger_state() == (False, False)

    def _matches_spin(self, spin):
        return spin in (-1, 1) and self._trigger_state() == (spin == 1, spin == -1)

    def offer(self, item):
        if item.spin and not self._matches_spin(item.spin):
            raise ValueError('position_spin_requires_trigger')
        if item.grasp_pose is not None and not self._tool_controls_neutral():
            raise ValueError('grasp_switch_requires_release')
        new = self.gate.released
        super().offer(item)
        if new:
            self._wrist_anchor = None

    def _motion_intent_current(self, planned):
        if planned.spin and not self._matches_spin(planned.spin):
            return False
        return super()._motion_intent_current(planned)

    def _checked_fk(self, joints, anchor, tolerance, workspaces):
        a = self.adapter
        if (not a._joints_inside_limits(joints) or a._cartesian_singularity_guarded(joints)):
            raise ValueError('grasp_tool_joint_limit')
        p, q = a.position_model.forward(joints)
        if (not math.dist(p, anchor) <= tolerance
                or not all(w.contains_feedback(p) for w in workspaces)):
            raise ValueError('grasp_tool_tcp_limit')
        return p, q

    def wrist_command(self, workspace, sample):
        item = self.gate.latest
        if item is None or self.gate.released or not self._matches_spin(item.spin):
            return None
        if self._wrist_anchor is None:
            self._wrist_anchor = tuple(sample.actual_tcp.p)
        point = self._wrist_anchor
        # Post-multiplication rotates about the calibrated tool's local Z.
        # A J6-only increment would move an eccentric TCP.
        rotation = Rotation.from_quat(sample.actual_tcp.q)
        delta = Rotation.from_rotvec([0., 0., item.spin * WRIST_LEAD_RAD])
        goal = Pose(p=point, q=(rotation * delta).as_quat())
        try:
            joints = tuple(map(float, self.kinematics.inverse(goal, sample.actual_q, local_limit=.10)))
            for start in (sample.actual_q, sample.target_q):
                if max(abs(x-y) for x,y in zip(start, joints, strict=True)) > .10:
                    return None
                for q in np.linspace(start, joints, 5):
                    p, quat = self._checked_fk(q, point, .0005, (workspace,))
                    expected = self.orientation_at(self.grasp_pose, p, roll=self.wrist_roll(p, quat))
                    if angle(quat, expected) > ARRIVAL_RAD:
                        return None
            if angle(quat, goal.q) > ARRIVAL_RAD:
                return None
        except ValueError:
            return None
        return goal, joints

    def grasp_switch_path(self, target, start):
        # Uniform spacing is required by the inherited live branch monitor.
        # Keep both workspace checks even if side and top share the site box.
        spaces = self.workspaces['side'], self.workspaces['top']
        point = start.actual_tcp.p
        if math.dist(point, target.p) > 1e-9 or any(w.clearance(point) < 0 for w in spaces):
            raise ValueError('grasp_switch_unreachable')
        for q in (start.actual_q, start.target_q):
            _, quat = self._checked_fk(q, point, ARRIVAL_M, spaces)
            if angle(quat, start.actual_tcp.q) > ARRIVAL_RAD:
                raise ValueError('grasp_switch_start_changed')
        curve = Slerp([0, 1], Rotation.from_quat([start.actual_tcp.q, target.q]))
        seed = start.actual_q
        path = []
        for rotation in curve(np.linspace(0, 1, 97)[1:]):
            pose = Pose(p=point, q=rotation.as_quat())
            end = tuple(map(float, self.kinematics.inverse(pose, seed, local_limit=.10)))
            travel = max(abs(x-y) for x,y in zip(seed, end, strict=True))
            if not travel <= .10:
                raise ValueError('grasp_switch_branch_change')
            for q in np.linspace(seed, end, max(3, math.ceil(travel/.025)+1))[1:]:
                _, quat = self._checked_fk(q, point, ARRIVAL_M, spaces)
            if angle(quat, pose.q) > ARRIVAL_RAD:
                raise ValueError('grasp_switch_unreachable')
            path.append((pose, end))
            seed = end
        return path

    async def change_pose(self, intent, start):
        # Both transports use the field midpoint/endpoint branch checks,
        # fresh stationary re-read, one guarded in-place movel and settle.
        await RealTowardJSweepSession.change_pose(self, intent, start)

    async def snapshot(self, *, following=False):
        sample = await super().snapshot(following=following)
        if self._grasp_switch_feedback is not None:
            for joints, feedback in ((sample.actual_q, sample.actual_tcp),
                                     (sample.target_q, sample.target_tcp)):
                if not all(w.contains_feedback(feedback.p) for w in self.workspaces.values()):
                    raise ValueError('grasp_workspace')
                if getattr(self.adapter, 'direct_docker', False) is True:
                    RealTowardJSweepSession._check_grasp_switch_feedback(self, joints, feedback.q)
        return sample
