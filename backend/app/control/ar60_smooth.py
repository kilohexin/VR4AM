"""Isolated AR60 spatial taper. No network, SDK construction or scheduler changes."""
from collections import deque
import math

from app.control.ar60 import FAST, FINE, INPUT_NS, RealSweep60Session, smoothstep
from app.schemas.messages import Pose

PROFILE = "ar60-spatial-smooth-v1"
NEAR = .025
FAR = .130
TRANSFER = .095


def distance_budget(distance):
    return FINE + (FAST - FINE) * smoothstep((distance - NEAR) / (FAR - NEAR))


class SmoothSweepSession(RealSweep60Session):
    """Port of Docker Finish. Keep the operator endpoint separate from the next feasible aim."""

    lead_profile = PROFILE

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.history = deque(maxlen=12)
        self._clear_turn()

    def _clear_turn(self):
        self.history.clear()
        self.brake_point = self.brake_ns = None
        self.carry = 0
        self.usable = FAST
        self.aim_kind = "spatial"

    def offer(self, intent):
        was_released = self.gate.released
        super().offer(intent)
        if was_released or self.gate.released or intent.spin or intent.sweep is None:
            self._clear_turn()
        if self.gate.released or intent.spin or intent.sweep is None:
            return
        t = intent.received_ns
        while self.history and t - self.history[0][0] > INPUT_NS:
            self.history.popleft()
        self.history.append((t, tuple(v * self.sweep_scale for v in intent.sweep)))

    def _current_grip(self):
        frame = self.gate.latest
        return (not self.gate.released and frame is not None and frame.kind == "held"
                and not frame.spin and frame.sweep is not None
                and 0 <= self.clock() - frame.received_ns < INPUT_NS)

    def tracking_lead(self, workspace, goal, actual):
        distance = math.dist(goal, actual)
        if not self._current_grip() or distance < NEAR:
            return min(FINE, super().tracking_lead(workspace, goal, actual))
        return min(self.usable, distance_budget(distance))

    def _reverse(self, w, p, goal):
        if len(self.history) < 2:
            return False
        (t, a), (u, b) = self.history[0], self.history[-1]
        if u - t < 35_000_000:
            return False
        r = math.hypot(*p[:2])
        gap = ((w.heading(goal) - w.heading(p)) * r, math.hypot(*goal[:2]) - r, goal[2] - p[2])
        delta = ((b[0] - a[0]) * r, b[1] - a[1], b[2] - a[2])
        return (math.hypot(*delta) > .008 and
                sum(x*y for x, y in zip(gap, delta)) < -.65 * math.hypot(*gap) * math.hypot(*delta))

    def _aim(self, w, sample, goal, previous):
        self.aim_kind = "spatial"
        p = sample.actual_tcp.p
        if self._reverse(w, p, goal):
            self.brake_ns = self.clock()
            self.carry = 0
            if self.brake_point is None:
                self.aim_kind = "brake"
                self.brake_point = tuple(p)
                return self.brake_point
            self.aim_kind = "wait_brake"
            return previous
        self.brake_point = None
        r = math.hypot(*p[:2])
        turn = w.heading(goal) - w.heading(p)
        lateral = abs(turn) * r
        if (self.brake_ns is not None and self.clock() - self.brake_ns < 750_000_000
                and len(self.history) > 1):
            a, b = self.history[0][1], self.history[-1][1]
            yaw_motion = abs(b[0] - a[0]) * r
            if yaw_motion >= math.hypot(b[1]-a[1], b[2]-a[2]) and yaw_motion > .005:
                self.carry = 0
                if lateral < .010:
                    self.aim_kind = "wait_brake"
                    return previous
                self.aim_kind = "pivot"
                return w._clip_yaw(p, turn, *w._command_bounds(p))

        dr = math.hypot(*goal[:2]) - r
        distance = math.dist(goal, p)
        # Carry the extension rule below 95 mm only after a large same-direction sweep.
        large = lateral >= TRANSFER
        continued = (self.carry * turn * r > .010 and lateral <= TRANSFER and distance >= .030)
        if dr <= 0 or not (large or continued):
            self.carry = 0
            return goal
        arc = math.hypot(lateral, goal[2] - p[2])
        gain = smoothstep((abs(sample.actual_q[2]) - .30) / .9)
        limit = .010 * gain * max(1., arc / distance_budget(distance))
        if large:
            path_limit = min(abs(w._command_lower[0]), w._command_upper[1], abs(w._command_lower[1])) - .009
            if r < path_limit:
                limit = min(limit, path_limit - r)
        if dr <= limit:
            if large and not continued:
                self.carry = 0
            return goal
        aim = tuple(w.frame.apply(w.sector.point(w.heading(goal), r + limit, goal[2])))
        if not large and w.clearance(aim) < min(0., w.clearance(p)) - 1e-9:
            return goal
        self.aim_kind = "slide"
        if large:
            self.carry = math.copysign(1., turn)
        return aim

    def sweep_aim(self, w, sample, goal, previous):
        self.usable = FAST
        aim = self._aim(w, sample, goal, previous)
        if previous is None or self.aim_kind not in ("slide", "spatial"):
            return aim
        p = sample.actual_tcp.p
        ahead = math.dist(previous, p)
        if math.dist(aim, p) < FAR or not .008 <= ahead <= .034:
            return aim
        old = tuple(x-y for x,y in zip(previous,p))
        new = tuple(x-y for x,y in zip(w.next_target(aim,p,FAST),p))
        projection = sum(x*y for x,y in zip(old,new)) / ahead
        if projection >= .98 * math.hypot(*new):
            excess = max(0., projection - ahead - .027)
            self.usable -= min(.007, .65 * excess) * smoothstep((ahead - .008) / .010)
        return aim

    def _sweep_target_changed(self, *args, **kwargs):
        if self.aim_kind == "wait_brake":
            return False
        return super()._sweep_target_changed(*args, **kwargs)

    def _lead_lengths(self, cap, p, goal):
        yield cap
        # After the full reach fails, try the ordinary J1 arc before
        # descending the coarse IK ladder. A 1 mm change in demand used to
        # remove a 50 mm fallback entirely and produce a 40 -> 50 mm jump.
        # Never use this shortcut for a pivot, a brake or a mixed-axis aim.
        r = math.hypot(*p[:2])
        shorter = [v for v in (.050, .040, .030, .020) if v < cap-.002]
        if (self.aim_kind == "spatial" and cap > .10*r > FINE
                and abs(math.hypot(*goal[:2])-r) < 1e-8
                and abs(goal[2]-p[2]) < 1e-8):
            # Stay just inside 0.10 rad after frame-transform roundoff.
            shorter.append((.10 - 1e-9)*r)
        yield from sorted(shorter, reverse=True)
        yield min(.014, cap/2)
        yield min(.007, cap/4)

    def _checked_point(self, w, sample, goal, pt, length):
        p = sample.actual_tcp.p
        if math.dist(p,pt) > length+1e-9 or w.clearance(pt) < min(0., w.clearance(p))-1e-9:
            return None
        if math.dist(goal,pt) > math.dist(p,goal)+1e-8:
            return None
        target = Pose(p=pt, q=self.orientation_at(self.grasp_pose,pt))
        joints = self.goal_joints(w,target,sample)
        return None if joints is None else (target, joints)

    def _refine(self, w, sample, goal, length, failed, solution):
        # A coarse fallback can halve the lead even when just one joint
        # barely exceeded its local range. Spend at most one more IK check
        # between the feasible and rejected lengths. Never scale joint targets.
        p = sample.actual_tcp.p
        if (self.aim_kind != "spatial" or failed is None or failed <= FINE
                or self._reverse(w, p, goal)):
            return solution
        delta = tuple(a-b for a,b in zip(solution[1], sample.actual_q, strict=True))
        peak = max(map(abs, delta))
        if not .001 < peak < .095 or sum(a*b for a,b in zip(delta,sample.actual_qd,strict=True)) < 0:
            return solution
        trial = min(failed*.98, length*.095/peak)
        if trial < length+.0005:
            return solution
        point = w.next_target(goal, p, trial)
        improved = self._checked_point(w, sample, goal, point, trial)
        if improved and math.dist(goal,point) < math.dist(goal,solution[0].p):
            return improved
        return solution

    def next_command(self, w, goal, orientation, sample):
        p = sample.actual_tcp.p
        r = math.hypot(*p[:2])
        cap = self.tracking_lead(w, goal, p)
        failed = None
        for length in self._lead_lengths(cap, p, goal):
            point = w.next_target(goal, p, length)
            options = [point]
            if (self.aim_kind == "slide" and abs(w.heading(point)-w.heading(p))*r > .006
                    and math.hypot(*point[:2]) > r+.0001):
                options.append(tuple(w.frame.apply(w.sector.point(w.heading(point),r,point[2]))))
            for pt in options:
                if not self._current_grip():
                    return None
                solution = self._checked_point(w, sample, goal, pt, length)
                if solution is not None:
                    if not self._current_grip():
                        return None
                    solution = self._refine(w, sample, goal, length, failed, solution)
                    return solution if self._current_grip() else None
            failed = length
        return None
