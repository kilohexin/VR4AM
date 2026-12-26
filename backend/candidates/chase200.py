"""Offline joint planning for the 200 mm experiment. No live adapter or SDK."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

from app.config import TELEOP_SINGULARITY_GUARD_RAD
from app.control.ar60 import smoothstep
from app.control.ar60_smooth import distance_budget
from app.control.docker_grasp_session import ARRIVAL_RAD, MdhReferenceModel
from app.control.finite_position_types import INPUT_NS, SWEEP_INPUT_LIMITS
from app.digital_twin.docker_kinematics import nominal_forward_batch
from app.schemas.messages import Pose
from candidates.staged_chase import SweepHistory, staged_budget, medium_budget
from candidates.follow import GripEndpoint, sweep_arc
from candidates.coast import cruise_lead
from candidates.glide import sweep_limit, TurnAnchor


MAX_LEAD = .200
SLOT = .100
FRESH = INPUT_NS / 1e9


def reserve_budget(gap, budget):
    """Limit the travel committed before a possible release, not the speed.

    At a half-metre gap, keep roughly 240 ms of travel at the nominal
    0.4 m sweep radius and 1.5 rad/s. Retain full reach for larger errors.
    """
    return min(budget, .145 + .055 * smoothstep((gap-.500)/.100))


def lead_budget(distance, closing, reversing):
    """Reserve some of the gap for motion already in progress over the next slot."""
    if not math.isfinite(distance) or distance < 0 or not math.isfinite(closing):
        raise ValueError('invalid_gap')
    if reversing:
        return min(distance, .018)
    base = min(distance, distance_budget(distance))
    projected = distance - SLOT * max(closing, 0.)
    return base + (MAX_LEAD-.060)*smoothstep((projected-.130)/.320)


@dataclass(frozen=True)
class Proposal:
    joints: tuple
    lead: float
    distance: float
    gap: float
    closing: float
    reversing: bool


class SpatialChase:
    """Pure planner for scaled, relative Grip and sampled telemetry in SI units.

    Each accepted proposal consumes one planning slot, including proposals
    dropped later by the simulator harness. There is no buffer of future jobs.
    """

    def __init__(self, settings, model, workspace, orientation, *, profile='adaptive'):
        self.reserve = profile == 'reserve'
        self.confirmed = profile == 'confirmed'
        self.coast = profile == 'coast'
        self.glide = profile == 'glide'
        self.medium = profile == 'medium' or self.confirmed or self.coast or self.glide
        self.staged = profile == 'staged' or self.medium
        if self.reserve or self.staged:
            profile = 'axis'
        if profile not in ('adaptive', 'arc60', 'arc200', 'coupled', 'balanced', 'responsive', 'pace', 'axis'):
            raise ValueError('unknown_candidate')
        self.profile = profile
        self.model = model
        self.w = workspace
        self.reference = Rotation.from_quat(orientation)
        margin = settings.joint_limit_margin_rad
        self.ik = MdhReferenceModel(model.tool, np.add(settings.soft_joint_min_rad, margin),
                                   np.subtract(settings.soft_joint_max_rad, margin))
        self.endpoint = GripEndpoint()
        self.release()

    def release(self):
        self.endpoint.reset()
        self.previous_fast = None
        self.previous_used = None
        self.anchor = TurnAnchor() if self.glide else None
        self.history = SweepHistory() if self.staged else None
        self.last_rebase = None
        self.brake_until = -math.inf
        self.reason = 'released'
        self.latest = self.goal = None
        self.turn_axes = set()
        self.last_slot = -math.inf
        self.turn_pending = False

    def observe(self, t, p, hand):
        if (not math.isfinite(t) or len(hand)!=3 or not self.w.contains_feedback(p)
                or not all(math.isfinite(v) and abs(v)<=limit
                           for v,limit in zip(hand,SWEEP_INPUT_LIMITS,strict=True))
                or self.latest is not None and not 0 < t-self.latest < FRESH):
            self.release()
            raise ValueError('invalid_grip_sample')
        if self.latest is None:
            if any(hand):
                raise ValueError('grip_zero_required')
            self.goal = tuple(p)
        if self.profile in ('responsive', 'pace', 'axis') and self.latest is not None:
            axis = self.endpoint.axes[0]
            radius = math.hypot(*p[:2])
            retreat = (axis.extreme-hand[0])*axis.direction*radius
            speed = (self.endpoint.last[0]-hand[0])*axis.direction*radius/(t-self.latest)
            if .006 <= retreat < .010 and speed >= .20:
                # One planning opportunity to brake. Never change the endpoint
                # until GripEndpoint confirms the full direction excursion.
                self.brake_until = t+SLOT
            elif speed < 0 or retreat < .006:
                self.brake_until = -math.inf
        self.goal = self.endpoint.advance(self.w,p,self.goal,hand)
        if self.endpoint.rebased:
            self.previous_fast = None
            self.turn_pending = True
            self.turn_axes.update(self.endpoint.rebased)
            self.last_rebase = (t,self.endpoint.rebased)
        if self.staged:
            self.history.observe(t, self.w.heading(self.goal), math.hypot(*p[:2]),
                                 0 in self.endpoint.rebased)
        self.latest = t

    def _valid(self, q):
        return (q.shape==(6,) and np.isfinite(q).all()
                and np.all(q>=self.ik.lower) and np.all(q<=self.ik.upper)
                and min(abs(q[2]),abs(q[4])) > TELEOP_SINGULARITY_GUARD_RAD)

    def _orientation(self, p):
        return Rotation.from_rotvec([0.,0.,self.w.heading(p)])*self.reference

    def _xyz(self,q):
        return self.model.forward(q)[0]

    def _path(self, q, target, end):
        # Check candidates from both measured and controller target states.
        # Interpolation samples are geometry checks only; only the endpoint
        # can be sent to the dedicated simulator.
        paths = []
        for start in (q, target):
            travel = max(abs(end-start))
            if travel > .65:
                self.reason = 'joint_travel'
                return False
            path = np.linspace(start, end, max(5,math.ceil(travel/.025)+1))
            if (np.any(np.min(np.abs(path[:,[2,4]]),axis=0)<=TELEOP_SINGULARITY_GUARD_RAD)
                    or np.any(start[[2,4]]*end[[2,4]]<=0)):
                self.reason = 'branch'
                return False
            paths.append(path)
        return self._poses_ok(nominal_forward_batch(np.concatenate(paths),self.model.tool))

    def _poses_ok(self,poses):
        for p,quat in poses:
            if not self.w.contains_feedback(p):
                self.reason = 'path_workspace'
                return False
            if (self._orientation(p).inv()*Rotation.from_quat(quat)).magnitude() > ARRIVAL_RAD:
                self.reason = 'path_orientation'
                return False
        return True

    def _planning_goal(self,p):
        if self.profile not in ('responsive', 'pace', 'axis'):
            return self.goal
        radius = math.hypot(*self.goal[:2])
        here = math.hypot(*p[:2])
        height = self.goal[2]
        if self.profile == 'axis':
            # A radial reversal must not collapse the unrelated sweep.
            # Clamp only a local waypoint, never modify the tracked goal.
            if 1 in self.turn_axes:
                radius = here+max(-.018,min(.018,radius-here))
            if 2 in self.turn_axes:
                height = p[2]+max(-.018,min(.018,height-p[2]))
        transverse = math.hypot(radius-here,height-p[2])
        # Shorten the local sweep horizon without pushing reach or lift
        # beyond the operator's endpoint, or changing the endpoint itself.
        start = self.w.heading(p)
        turn = self.w.heading(self.goal)-start
        weight = smoothstep((abs(turn)-.24)/.45)*smoothstep((transverse-.003)/.020)
        if self.profile == 'axis':
            weight *= smoothstep((radius-here)/.010)
        return self.w.point(start+turn/(1.+weight),radius,height)

    def _solve(self, p, q, length):
        pt = self.w.next_target(self._planning_goal(p),p,length)
        coupled = self.profile=='coupled' and abs(self.w.heading(pt)-self.w.heading(p))>.08
        if coupled:
            # Restrict simultaneous reach/lift, without slowing a pure yaw.
            # Reproject to account for the lateral tool offset.
            rotated = self.w.point(self.w.heading(pt),math.hypot(*p[:2]),p[2])
            transverse = math.dist(rotated,pt)
            if transverse > .005:
                reduced = tuple(a+.005*(b-a)/transverse for a,b in zip(rotated,pt,strict=True))
                pt = self.w.next_target(reduced,p,length)
        if (math.dist(p,pt) > length+1e-9 or math.dist(pt,self.goal)>math.dist(p,self.goal)+1e-9
                or self.w.clearance(pt) < min(0.,self.w.clearance(p))-1e-9):
            return None
        # Exact J1-only fast path. For mixed motion walk the local IK branch
        # in small increments, never scaling an unchecked joint displacement.
        if abs(math.hypot(*pt[:2])-math.hypot(*p[:2]))<1e-8 and abs(pt[2]-p[2])<1e-8:
            end = q.copy()
            end[0] += self.w.heading(pt)-self.w.heading(p)
        else:
            # Joint one rotates the entire chain. Solve only the remaining
            # displacement in its rotated plane; validate the full path below.
            end = q.copy()
            heading = self.w.heading(pt)
            end[0] += heading-self.w.heading(p)
            rotated = self.w.point(heading,math.hypot(*p[:2]),p[2])
            steps = max(1,math.ceil(math.dist(rotated,pt)/.014))
            for fraction in np.linspace(0.,1.,steps+1)[1:]:
                waypoint = tuple(a+fraction*(b-a) for a,b in zip(rotated,pt,strict=True))
                pose = Pose(p=waypoint,q=self._orientation(waypoint).as_quat())
                try:
                    end = self.ik.inverse(pose,end,local_limit=.10)
                except ValueError:
                    return None
                if not self._valid(end):
                    return None
        if coupled and max(abs(end[1:4]-q[1:4]))>.030:
            return None
        if not self._valid(end):
            return None
        actual = self._xyz(end)
        if math.dist(actual,pt)>.00005 or math.dist(actual,p)>length+1e-7:
            return None
        return end

    def plan(self, now, stamp, actual, target, rate, *, slot_time=None):
        self.previous_used = None
        previous = self.previous_fast
        self.previous_fast = None
        self.reason = 'stale_or_not_due'
        # The outer dispatch loop owns cadence. Freshness always uses the
        # actual clock after the aim, FK and workspace checks have run.
        slot = now if slot_time is None else slot_time
        if (self.latest is None or not 0 <= now-self.latest < FRESH
                or not 0 <= now-stamp < FRESH or not stamp <= slot <= now
                or slot-self.last_slot < SLOT-1e-9):
            return None
        fast = False
        self.reason = 'telemetry'
        q, prior, v = (np.asarray(x,dtype=float) for x in (actual,target,rate))
        if not self._valid(q) or not self._valid(prior) or v.shape!=(6,) or not np.isfinite(v).all():
            return None
        p = self._xyz(q)
        if not self.w.contains_feedback(p):
            return None
        d = np.subtract(self.goal,p)
        yaw = self.w.heading(self.goal)-self.w.heading(p)
        lateral = yaw * math.hypot(*p[:2])
        gap = math.hypot(lateral, math.hypot(*self.goal[:2])-math.hypot(*p[:2]), d[2])
        if gap < .0008:
            self.reason = 'at_goal'
            return None
        if abs(d[2])<1e-8 and abs(math.hypot(*p[:2])-math.hypot(*self.goal[:2]))<1e-8:
            closing = math.copysign(math.hypot(*p[:2]),yaw)*v[0]
        else:
            closing = float(np.dot(self.model.jacobian(q)[:3]@v,d)/max(math.hypot(*d),1e-9))
        reversing = self.turn_pending
        if self.profile in ('adaptive','coupled','balanced','responsive', 'pace', 'axis'):
            brake_all = reversing and (self.profile != 'axis' or 0 in self.turn_axes)
            budget = lead_budget(gap,closing,brake_all)
        else:
            budget = sweep_arc(gap, .060 if self.profile=='arc60' else .200,
                               held=True,reversing=reversing)
        if self.profile in ('responsive', 'pace', 'axis'):
            # Discount existing forward speed from the maximum outstanding
            # travel. A release can only suppress future targets.
            threshold = .30 if self.profile in ('pace','axis') else 0.
            budget = min(budget,max(.06,MAX_LEAD-.18*max(0.,closing-threshold)))
            if self.staged and not brake_all and abs(lateral) > .5*gap:
                sustained = self.history.sustained(yaw, math.hypot(*p[:2]))
                budget = staged_budget(gap, closing, self.history.age(now), sustained)
                if self.confirmed:
                    fast = sustained and closing > .40 and not reversing
                    if (not fast or previous is None or previous[2]*yaw <= 0
                            or not 0 < stamp-previous[0] <= 1.5*SLOT):
                        budget = min(budget,.160)
                    else:
                        self.previous_used = previous
                        gain = smoothstep((previous[1]-.400)/.090)
                        budget = min(budget,.160+.040*gain)
                if self.medium:
                    budget = medium_budget(gap, budget)
                if self.coast and abs(lateral) >= gap - 1e-9:
                    budget = cruise_lead(budget, gap, closing, sustained)
                if self.glide and abs(lateral) >= gap - 1e-9:
                    budget = sweep_limit(budget,gap,closing,self.history.age(now),sustained)
                    budget = self.sweep_horizon(budget,gap,closing,sustained)
            if self.glide:
                if closing<0 and abs(lateral)>=gap-1e-9:
                    budget = self.anchor.limit(budget,self.w.heading(p),self.w.heading(self.goal),
                                               math.hypot(*p[:2]),brake_all)
                else:
                    self.anchor = TurnAnchor()
            if now < self.brake_until and abs(lateral)>.5*gap and closing>0:
                budget = min(budget,.018)
        if self.profile in ('balanced','responsive', 'pace', 'axis'):
            # Preserve the same polar path when rotating while lifting or
            # reaching. Avoid a long J1 move coupled to tiny wrist updates.
            pt = self.w.next_target(self._planning_goal(p),p,budget)
            angle = abs(self.w.heading(pt)-self.w.heading(p))
            transverse = math.hypot(math.hypot(*pt[:2])-math.hypot(*p[:2]),pt[2]-p[2])
            max_turn = .24 if self.profile in ('pace','axis') else .27
            if transverse>.001 and angle>max_turn:
                budget *= max_turn/angle
        if self.reserve:
            budget = reserve_budget(gap,budget)
        self.last_slot = slot
        self.reason = 'no_solution'
        for length in [budget]+[x for x in (.150,.100,.060,.040,.020,.014,.007) if x < budget-.001]:
            end = self._solve(p,q,length)
            if end is not None and self._path(q,prior,end):
                distance = math.dist(p,self._xyz(end))
                if fast:
                    self.previous_fast = (stamp, closing, yaw)
                self.turn_pending = False
                self.turn_axes.clear()
                self.reason = 'planned'
                return Proposal(tuple(map(float,end)),length,distance,gap,closing,reversing)
        return None

    def sweep_horizon(self,budget,gap,closing,sustained):
        return budget
