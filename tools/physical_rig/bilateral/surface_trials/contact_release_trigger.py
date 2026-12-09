"""Pure, one-shot moving-unload pattern detector; no motor I/O.

This supplies a proposed event witness, never a hardware permission. A caller
must retain independent raw/source/phase/limits checks and a bounded withdrawal
protocol. Device receive and observer arrival clocks must share the same epoch.
"""
import math
from collections import deque
from dataclasses import dataclass

POSITION_BIN=25/65535.


@dataclass(frozen=True)
class Observation:
    axis:int
    sequence:int
    receive_time:float
    arrival_time:float
    position:float
    absolute_valid:bool
    target_active:bool


class MovingUnloadTrigger:
    """Latch the first qualified pattern in a fixed8..25.9s observation window."""
    def __init__(self,go_time,face):
        if not math.isfinite(go_time) or go_time<0 or face not in ('upper','lower'):
            raise ValueError('Invalid trigger epoch or face')
        self.go_time=go_time;self.face=face;self.sign=-1 if face=='upper'else 1
        self.boundary=-328.99126610741183 if face=='upper'else -334.6786850441074
        self.histories={i:deque(maxlen=64)for i in (1,2,3)}
        self.last={};self.now=None;self.near_face=False;self.event=None;self.expired=False

    def observe(self,observation):
        o=observation
        if not isinstance(o,Observation) or type(o.axis)is not int or o.axis not in self.histories or type(o.sequence)is not int or o.sequence<=0:
            raise ValueError('Invalid observation identity')
        if not all(math.isfinite(v)for v in (o.receive_time,o.arrival_time,o.position)) or o.receive_time<0 or o.arrival_time<o.receive_time:
            raise ValueError('Invalid observation clocks or position')
        if type(o.absolute_valid)is not bool or type(o.target_active)is not bool:
            raise ValueError('Invalid observation validity flags')
        if self.now is not None and o.arrival_time<self.now:
            raise ValueError('Observer arrival clock regressed')
        previous=self.last.get(o.axis)
        if previous and (o.sequence<=previous.sequence or o.receive_time<previous.receive_time):
            raise ValueError('Repeated or reordered feedback')
        # All validation precedes mutation. A gap starts a new contiguous
        # history; the external protocol may independently require a STOP.
        if previous and (o.sequence!=previous.sequence+1 or o.receive_time<=previous.receive_time or o.receive_time-previous.receive_time>=.020):
            self.histories[o.axis].clear()
        self.now=o.arrival_time;self.last[o.axis]=o;self.histories[o.axis].append(o)
        for h in self.histories.values():
            while h and h[0].receive_time<self.now-.020:h.popleft()
        if o.axis==2 and o.receive_time>=self.go_time and o.absolute_valid and o.target_active:
            if self.sign*(o.position-self.boundary)<=2*POSITION_BIN:self.near_face=True
        if self.event is not None:return self.event
        if self.now>=self.go_time+25.9:self.expired=True;return None
        if self.expired or self.now<self.go_time+8 or not self.near_face:return None
        axes={}
        for axis,h in self.histories.items():
            if len(h)<5 or self.now-h[0].receive_time<.015 or self.now-h[-1].receive_time>=.020:return None
            if any(not p.absolute_valid or not p.target_active for p in h):return None
            direction=self.sign if axis in (1,2)else -self.sign
            delta=h[-1].position-h[0].position
            if direction*delta<POSITION_BIN-1e-8:return None
            axes[str(axis)]=dict(samples=len(h),delta_mrad=delta*1000,
                last_age_ms=(self.now-h[-1].receive_time)*1000,
                last_feedback_count=h[-1].sequence,latest_host_time=h[-1].arrival_time)
        clearance=self.sign*(self.histories[2][-1].position-self.boundary)
        if clearance<2*POSITION_BIN:return None
        self.event=dict(host_time=self.now,relative_time=self.now-self.go_time,
            clearance_mrad=clearance*1000,axes=axes)
        return self.event
