"""V1.1 only. Pair consecutive XR and Grip messages without renewing a write lease."""
from dataclasses import dataclass
import asyncio
import math

from app.control.finite_position_types import INPUT_NS

# The old input remains in the gate, with its original timestamps. An
# unconfirmed packet cannot move this deadline or become a planning sample.
PAIR_DEADLINE_NS = 180_000_000
# The first new *matched* pair must arrive within the existing deadline.
# Give that sequence a bounded chance to drain. Never extend on silence,
# heartbeat alone or repeated packets. No motion authority while pending.
PAIR_DRAIN_NS = 60_000_000


@dataclass(frozen=True)
class Pair:
    seq: int
    client_ms: float
    received: int
    grip_seq: int

    @classmethod
    def from_frame(cls, beat, grip_seq):
        if beat is None:
            return None
        f=beat.frame
        if (not f.tracking_valid or f.visibility!='visible' or not hasattr(f,'seq')
                or not hasattr(f,'client_mono_ms') or not math.isfinite(f.client_mono_ms)
                or f.right.grip or f.right.trigger>=.65):
            return None
        return cls(f.seq,f.client_mono_ms,beat.received_ns,grip_seq)

    def follows(self, other):
        return (self.seq==other.seq+1 and self.grip_seq==other.grip_seq+1
                and 0<self.client_ms-other.client_ms<100 and self.received>other.received)


class GripSync:
    def __init__(self,*,allow_drain=False):
        self.allow_drain=allow_drain
        self.changed=asyncio.Event()
        self.reset()

    def reset(self):
        self.last=self.first=self.pending=None
        self.deadline=None
        self.confirmed_seq=-1
        self.changed.set()

    def accepted(self,item,beat):
        self.changed.set()
        if item.kind!='held' or item.sweep is None or item.spin:
            self.reset()
            return
        self.last=Pair.from_frame(beat,item.seq)
        if self.deadline is not None:
            self.confirmed_seq=item.seq
            self.deadline=self.first=self.pending=None

    def eligible(self,active,beat,now):
        if self.last is None or self.last.grip_seq!=active.seq:
            return False
        limit=min(self.last.received,active.received_ns)+PAIR_DEADLINE_NS
        if self.allow_drain and self.pending is not None:
            limit+=PAIR_DRAIN_NS
        if now>=limit or now<active.received_ns:
            return False
        ref=self.pending or self.last
        current=Pair.from_frame(beat,ref.grip_seq)
        if current is None or not ref.received<=current.received<=now:
            return False
        if current!=ref and not Pair.from_frame(beat,ref.grip_seq+1).follows(ref):
            return False
        self.deadline=limit
        return True

    def confirm(self,old,item,beat,now):
        # No packet is retained as a target. Only sequence/timing evidence is
        # accumulated. Missing pairs, restarted clocks and tool commands fail.
        pair=Pair.from_frame(beat,item.seq)
        if (pair is None or self.deadline is None or now>=self.deadline
                or item.session_id!=old.session_id or item.generation!=old.generation
                or item.sweep is None or item.spin or item.pitch or any(item.vector)
                or not pair.follows(self.pending or self.last)
                or not pair.received<=item.received_ns<=now
                or now-pair.received>=INPUT_NS):
            raise ValueError('position_input_expired')
        if self.first is None:
            self.first=pair
            if self.allow_drain:
                self.deadline+=PAIR_DRAIN_NS
        self.pending=pair
        # Require two independent updates, not a same-tick backlog. Compare
        # clock differences only. The next usable pair must have caught up.
        excess=(now-self.last.received)/1e6-(pair.client_ms-self.last.client_ms)
        return pair.received-self.first.received>=8_000_000 and abs(excess)<=60

    def paired(self,beat):
        return self.last is None or self.last==Pair.from_frame(beat,self.last.grip_seq)
