"""Kinematic proposals only. Never owns an SDK client or executes a withdrawal."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from app.config import TELEOP_SINGULARITY_GUARD_RAD
from app.control.docker_grasp_session import WRIST_LEAD_RAD
from app.schemas.messages import Pose


@dataclass(frozen=True)
class DownGraspPreview:
    withdrawal_m: float
    approach: tuple
    turn: tuple


class ToolGeometry:
    def __init__(self, model, ik, workspace, top):
        self.model = model
        self.ik = ik
        self.workspace = workspace
        self.top = Rotation.from_quat(top)

    def _point(self, joints):
        q = np.asarray(joints)
        if (q.shape != (6,) or not np.isfinite(q).all()
                or np.any(q < self.ik.lower) or np.any(q > self.ik.upper)
                or min(abs(q[2]), abs(q[4])) <= TELEOP_SINGULARITY_GUARD_RAD):
            raise ValueError('invalid_tool_configuration')
        p, quat = self.model.forward(joints)
        if not self.workspace.contains_feedback(p):
            raise ValueError('tool_outside_workspace')
        return p, Rotation.from_quat(quat)

    def _segment(self, start, end, point, *, tolerance=.0005):
        travel = float(np.max(np.abs(np.subtract(start, end))))
        for q in np.linspace(start, end, max(5, math.ceil(travel/.025)+1)):
            p, _ = self._point(q)
            if math.dist(p, point) > tolerance:
                raise ValueError('tool_center_departure')

    def roll(self, actual, target, anchor, direction):
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError('invalid_roll_direction')
        _, origin = self._point(actual)
        axis = Rotation.from_rotvec([0, 0, direction*WRIST_LEAD_RAD])
        pose = Pose(p=anchor, q=tuple((origin*axis).as_quat()))
        end = tuple(self.ik.inverse(pose, actual, local_limit=.10))
        for start in (actual, target):
            if max(abs(x-y) for x,y in zip(start,end,strict=True)) > .10:
                raise ValueError('roll_branch_change')
            self._segment(start, end, anchor)
        return end

    def _turn(self, q):
        p, orientation = self._point(q)
        down = Rotation.from_rotvec([0, 0, self.workspace.heading(p)]) * self.top
        curve = Slerp([0,1], Rotation.concatenate([orientation,down]))
        path = []

        def append_segment(start, a, b, depth=0):
            pose = Pose(p=p, q=tuple(curve(b).as_quat()))
            end = tuple(self.ik.inverse(pose, start, local_limit=.35))
            try:
                self._segment(start, end, p, tolerance=.001)
            except ValueError as exc:
                if str(exc) != 'tool_center_departure' or depth == 3:
                    raise
                mid = (a+b)/2
                via = append_segment(start, a, mid, depth+1)
                return append_segment(via, mid, b, depth+1)
            path.append(end)
            return end

        for i in range(24):
            q = append_segment(q, i/24, (i+1)/24)
        return tuple(path)

    def downward(self, joints, *, search_inward=False):
        """Prefer the existing TCP. An optional search yields a preview only."""
        start, orientation = self._point(joints)
        q = tuple(joints)
        approach = []
        for i in range(41 if search_inward else 1):
            if i:
                pt = self.workspace.advance(start, (0,0,0), (0,-i*.010,0))
                if math.dist(pt,start) < i*.010-1e-6:
                    return None
                pose = Pose(p=pt, q=tuple(orientation.as_quat()))
                try:
                    end = tuple(self.ik.inverse(pose, q, local_limit=.10))
                    origin, _ = self._point(q)
                    for t in np.linspace(0,1,5):
                        p, _ = self._point(np.add(q, t*np.subtract(end,q)))
                        if math.dist(p, np.add(origin,t*np.subtract(pt,origin))) > .001:
                            return None
                except ValueError:
                    return None
                q = end
                approach.append(end)
            try:
                turn = self._turn(q)
            except ValueError:
                continue
            return DownGraspPreview(math.dist(start, self._point(q)[0]), tuple(approach), turn)
        return None
