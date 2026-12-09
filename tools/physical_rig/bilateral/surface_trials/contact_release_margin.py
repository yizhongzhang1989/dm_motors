"""Moving-release evidence retained inside the window through a 4 ms delay.

The additional witness uses received packets in [event-15.9ms,event-0.1ms].
Thus both endpoints stay strictly inside the preceding20ms for any neutral
time in [event,event+4ms], with100us at each limiting boundary. It establishes
resolved inward movement inside that window, not future speed or net movement
after packets which have not arrived. The actual prezero audit remains needed.
"""
import copy
import math
from collections import deque

from contact_release_trigger import Observation, POSITION_BIN

INNER_OLDEST = .0159
INNER_NEWEST = .0001


def margin_packets(packets, stamp, direction):
    selected = [p for p in packets if stamp-INNER_OLDEST <= p.receive_time <= stamp-INNER_NEWEST]
    if len(selected) < 5:
        return None
    delta = selected[-1].position-selected[0].position
    if direction*delta < POSITION_BIN-1e-8:
        return None
    return dict(samples=len(selected), first_sequence=selected[0].sequence,
        last_sequence=selected[-1].sequence, first_receive_time=selected[0].receive_time,
        last_receive_time=selected[-1].receive_time, delta_mrad=delta*1000)


class MarginUnloadTrigger:
    """One-shot original full-window witness plus an interior movement pair."""
    def __init__(self, go_time, face):
        if not math.isfinite(go_time) or go_time < 0 or face not in ('upper','lower'):
            raise ValueError('Invalid trigger epoch or face')
        self.go_time=go_time;self.face=face;self.sign=-1 if face=='upper' else 1
        self.boundary=-328.99126610741183 if face=='upper' else -334.6786850441074
        self.histories={i:deque(maxlen=64) for i in (1,2,3)}
        self.last={};self.now=None;self.near_face=False;self.event=None;self.expired=False

    def observe(self, observation):
        o=observation
        if not isinstance(o,Observation) or type(o.axis)is not int or o.axis not in self.histories or type(o.sequence)is not int or o.sequence<=0:
            raise ValueError('Invalid observation identity')
        if not all(math.isfinite(v) for v in (o.receive_time,o.arrival_time,o.position)) or o.receive_time<0 or o.arrival_time<o.receive_time:
            raise ValueError('Invalid observation clocks or position')
        if type(o.absolute_valid)is not bool or type(o.target_active)is not bool:
            raise ValueError('Invalid observation validity flags')
        if self.now is not None and o.arrival_time<self.now:
            raise ValueError('Observer arrival clock regressed')
        previous=self.last.get(o.axis)
        if previous and (o.sequence<=previous.sequence or o.receive_time<previous.receive_time):
            raise ValueError('Repeated or reordered feedback')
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
            direction=self.sign if axis in (1,2) else -self.sign
            delta=h[-1].position-h[0].position
            if direction*delta<POSITION_BIN-1e-8:return None
            if margin_packets(h,self.now,direction) is None:return None
            axes[str(axis)]=dict(samples=len(h),delta_mrad=delta*1000,
                last_age_ms=(self.now-h[-1].receive_time)*1000,
                last_feedback_count=h[-1].sequence,latest_host_time=h[-1].arrival_time)
        clearance=self.sign*(self.histories[2][-1].position-self.boundary)
        if clearance<2*POSITION_BIN:return None
        self.event=dict(host_time=self.now,relative_time=self.now-self.go_time,
            clearance_mrad=clearance*1000,axes=axes)
        return self.event


def derive_witness(base):
    """Keep the frozen full-packet/binding checks; strengthen their witness."""
    class MarginWitness(base.MotionWitness):
        def __init__(self, go_time, face):
            super().__init__(go_time,face)
            self.detector=MarginUnloadTrigger(go_time,face)

        def verify(self, event, now):
            proof=super().verify(event,now)
            if proof is None:return None
            margins={}
            for axis in (1,2,3):
                interval=proof['packets'][str(axis)]
                selected=[p for p in self.histories[axis] if interval['first_sequence']<=p.sequence<=interval['last_sequence']]
                direction=self.detector.sign if axis in (1,2) else -self.detector.sign
                margin=margin_packets(selected,event['host_time'],direction)
                if margin is None:raise ValueError('Independent inward motion lacks4ms withdrawal margin')
                margins[str(axis)]=margin
            proof['motion_margin']=copy.deepcopy(margins)
            return proof

    class MarginBinding(base.ReleaseBinding):
        def __init__(self, go_time, face):
            super().__init__(go_time,face)
            self.witness=MarginWitness(go_time,face)

    return MarginWitness,MarginBinding
