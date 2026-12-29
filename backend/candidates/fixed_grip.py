"""Offline Grip candidate. No device selection or live backend registration."""
import asyncio
import math

from app.control.finite_position_types import INPUT_NS, SWEEP_INPUT_LIMITS
from app.robots.lebai_adapter import _STOP_JOINT_DRIFT_RAD, _STOP_TCP_DRIFT_M
from candidates.field_input import GripSync, Pair
from candidates.follow import GripEndpoint
from candidates.field_glide import ReleasePlanner
from candidates.chase200 import FRESH, SLOT, SpatialChase
from app.control.docker_grasp_session import SWEEP_TARGET_DELTA_M


from candidates.direct_follow import FixedEndpoint, FixedPlanner


class ContinuousGrip:
    """One hold, one origin. Release invalidates all planned/queued data."""
    def __init__(self, plan):
        self.plan = plan
        self.sync = GripSync()
        self.active = None
        self.after = -math.inf
        self.closed = False
        self.issued = False
        self.last_write = -math.inf
        self.previous = None
        self.inflight = None
        self.unknown = False
        self.stop = None

    def input(self, item, beat, p):
        if self.closed:
            raise ValueError('grip_closed')
        now = item.received_ns
        pair = Pair.from_frame(beat, item.seq)
        if (pair is None or not 0 <= now-pair.received < INPUT_NS or
                item.kind!='held' or item.sweep is None or item.spin or item.pitch
                or item.grasp_pose is not None or any(item.vector)):
            raise ValueError('invalid_grip')
        old = self.active
        if old is not None:
            if (item.session_id != old.session_id or item.generation != old.generation
                    or item.seq <= old.seq or now <= old.received_ns):
                raise ValueError('stale_grip')
            if now-min(old.received_ns,self.sync.last.received) >= INPUT_NS:
                if not self.sync.eligible(old,beat,now):
                    raise ValueError('position_input_expired')
                if not self.sync.confirm(old,item,beat,now):
                    return
        if self.sync.deadline is not None:
            self.plan.resume(now/1e9,p,item.sweep)
            self.after = now/1e9
        else:
            self.plan.observe(now/1e9,p,item.sweep)
        self.sync.accepted(item,beat)
        self.active = item

    def fresh(self, now, sample):
        return (not self.closed and self.active is not None and self.sync.deadline is None
                and self.after<=sample<=now and now-sample<FRESH
                and 0<=now-self.sync.last.received/1e9<FRESH
                and 0<=now-self.plan.latest<FRESH)

    async def dispatch(self, stamp, q, target, speed, clock, write, *, released=None):
        now = clock()
        if (not self.fresh(now,stamp) or self.inflight is not None
                or now-self.last_write<SLOT):
            return
        proposal = self.plan.plan(now,stamp,q,target,speed)
        if proposal is None:
            return
        point = self.plan.model.forward(proposal.joints)[0]
        if self.previous is not None and math.dist(point,self.previous)<SWEEP_TARGET_DELTA_M:
            return
        if proposal.distance>.2000001 or abs(proposal.joints[0]-q[0])>.5000001:
            raise ValueError('invalid_waypoint')
        # The timer callback may still be queued after synchronous planning.
        # Re-read the release signal before entering the one outbound call.
        if released is not None and released():
            return
        entry = clock()
        if not self.fresh(entry,stamp):
            return
        self.last_write = entry
        self.issued = True
        self.inflight = asyncio.current_task()
        try:
            async with asyncio.timeout(1.):
                mid = await write(proposal)
            if type(mid) is not int or mid<=0:
                raise RuntimeError('motion_unknown')
            self.previous = point
        except BaseException:
            self.closed = True
            self.unknown = True
            raise
        finally:
            self.inflight = None

    def release(self, send_stop, verify):
        if self.stop is None:
            self.closed = True
            self.active = None
            self.sync.reset()
            self.plan.release()
            async def ordered_stop():
                # No pending target can cross stop. Wait only for the
                # already-entered SDK write, never another planning slot.
                while self.inflight is not None:
                    await asyncio.sleep(.001)
                if self.issued:
                    await send_stop()
                if self.unknown:
                    raise RuntimeError('motion_unknown')
            self.stop = Release(ordered_stop,verify)
        return self.stop.start()


class Stable:
    """Require a continuous stationary span, independent of XR heartbeats."""
    def __init__(self):
        self.anchor = self.last = None

    def add(self, stamp, idle, q, v, target_v, p):
        if (any(len(a)!=6 for a in (q,v,target_v)) or len(p)!=3
                or not all(map(math.isfinite, [stamp,*q,*v,*target_v,*p]))
                or self.last is not None and stamp<=self.last):
            raise ValueError('bad_stop_sample')
        if self.last is not None and stamp-self.last>.15:
            self.anchor = None
        self.last = stamp
        if not idle or max(map(abs,(*v,*target_v)))>.02:
            self.anchor = None
            return False
        if (self.anchor is None or math.dist(p,self.anchor[2])>_STOP_TCP_DRIFT_M
                or any(abs(x-y)>_STOP_JOINT_DRIFT_RAD for x,y in zip(q,self.anchor[1]))):
            self.anchor = stamp, tuple(q), tuple(p)
        return stamp-self.anchor[0]>=.300


class Release:
    """One transaction per gesture. A slow receipt is pending, never success."""
    def __init__(self, send, verify, *, soft=1., hard=3.):
        self.send, self.verify = send, verify
        self.soft, self.hard = soft, hard
        self.task = self.rpc = None
        self.ready = self.late = False

    def start(self):
        if self.task is None:
            self.task = asyncio.create_task(self._finish())
        return asyncio.shield(self.task)

    async def _finish(self):
        try:
            self.rpc = asyncio.create_task(self.send())
            done,_ = await asyncio.wait([self.rpc],timeout=self.soft)
            if not done:
                self.late = True
                done,_ = await asyncio.wait([self.rpc],timeout=self.hard-self.soft)
                if not done:
                    raise TimeoutError('stop_reply_unknown')
            self.rpc.result()
            async with asyncio.timeout(1.):
                await self.verify()
            self.ready = True
        except Exception as exc:
            raise RuntimeError('stop_unverified') from exc


class GripOwner:
    """Single transport owner. No restart on an unresolved stop or held input."""
    def __init__(self):
        self.current = None

    def begin(self, plan, item, beat, position):
        old = self.current
        if old is not None and (old.stop is None or not old.stop.ready):
            raise ValueError('wait_for_verified_release')
        if any(item.sweep or ()) or item.sweep is None:
            raise ValueError('grip_zero_required')
        candidate = ContinuousGrip(plan)
        candidate.input(item,beat,position)
        self.current = candidate
        return candidate
