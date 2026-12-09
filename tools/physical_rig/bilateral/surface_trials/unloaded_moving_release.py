"""Causal unloaded-motion proposal and independent observer binding; no I/O.

The protocol always ends by START+26 s. A motion proposal may end it earlier
only in the original final motion window. Actual pre-zero motion remains a
separate raw-packet check after the experiment.
"""
from collections import deque
from dataclasses import dataclass
import copy
import math

PROTOCOL = 'motion_triggered_unloaded26_v1'
POSITION_BIN = 25 / 65535
WINDOWS = ((.02, 1, 5), (.1, 4, 31))
AUDITED_WINDOWS = ((.1, 4, 31),)
BEGIN, END, LIMIT, DEADLINE = 23.5, 25.9, 26., .004


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


@dataclass(frozen=True)
class Observation:
    axis: int
    sequence: int
    receive_time: float
    arrival_time: float
    position: float
    absolute_valid: bool
    target_active: bool


class Trigger:
    def __init__(self, go_time, *, direction_c=1, windows=WINDOWS):
        if type(direction_c) is not int or direction_c not in (-1, 1) or windows not in (WINDOWS, AUDITED_WINDOWS):
            raise ValueError("Explicit direction and supported motion windows required")
        self.direction_c, self.windows = direction_c, windows
        if not finite(go_time) or go_time < 0:
            raise ValueError('Invalid motion epoch')
        self.go_time = go_time
        self.histories = {i: deque(maxlen=128) for i in (1, 2, 3)}
        self.last = {}
        self.now = None
        self.event = None

    def observe(self, o, *, select_event=True):
        if type(select_event) is not bool:
            raise ValueError('Explicit boolean event-selection mode required')
        if not isinstance(o, Observation) or type(o.axis) is not int or o.axis not in self.histories or \
                type(o.sequence) is not int or o.sequence <= 0:
            raise ValueError('Invalid motion observation identity')
        if not all(finite(v) for v in (o.receive_time, o.arrival_time, o.position)) or \
                not 0 <= o.receive_time <= o.arrival_time or \
                type(o.absolute_valid) is not bool or type(o.target_active) is not bool:
            raise ValueError('Invalid motion observation value')
        if self.now is not None and o.arrival_time < self.now:
            raise ValueError('Motion arrival clock regressed')
        previous = self.last.get(o.axis)
        if previous and (o.sequence <= previous.sequence or o.receive_time <= previous.receive_time):
            raise ValueError('Motion packet order regressed or repeated')
        if previous and (o.sequence != previous.sequence + 1 or o.receive_time - previous.receive_time > .02):
            self.histories[o.axis].clear()
        self.now = o.arrival_time
        self.last[o.axis] = o
        self.histories[o.axis].append(o)
        if not select_event or self.event is not None or not self.go_time + BEGIN <= self.now < self.go_time + END:
            return None
        if len(self.last) != 3 or max(p.receive_time for p in self.last.values()) - \
                min(p.receive_time for p in self.last.values()) > .005:
            return None
        axes = {}
        for axis, history in self.histories.items():
            last = history[-1]
            if not 0 <= self.now - last.arrival_time <= .008 or not 0 <= self.now - last.receive_time <= .020:
                return None
            windows = {}
            for duration, needed, minimum_samples in self.windows:
                packets = [p for p in history if self.now-duration <= p.receive_time <= self.now]
                if len(packets) < minimum_samples or packets[0].receive_time > self.now-duration+.004:
                    return None
                if any(not p.absolute_valid or not p.target_active for p in packets):
                    return None
                if any(b.sequence != a.sequence+1 or not 0 < b.receive_time-a.receive_time <= .02
                       for a, b in zip(packets, packets[1:])):
                    return None
                bins = (packets[-1].position-packets[0].position)*self.direction_c*(1 if axis == 3 else -1)/POSITION_BIN
                if bins < needed-1e-6:
                    return None
                windows[str(duration)] = dict(first_feedback_count=packets[0].sequence,
                    samples=len(packets), first_receive_time=packets[0].receive_time,
                    last_receive_time=packets[-1].receive_time, directed_bins=bins)
            axes[str(axis)] = dict(last_feedback_count=last.sequence,
                latest_receive_time=last.receive_time, latest_host_time=last.arrival_time, windows=windows)
        self.event = dict(protocol=PROTOCOL, host_time=self.now, relative_time=self.now-self.go_time, axes=axes)
        return copy.deepcopy(self.event)


def event_clock(event, go, now):
    if type(event) is not dict or set(event) != {'protocol', 'host_time', 'relative_time', 'axes'} or \
            event['protocol'] != PROTOCOL:
        raise ValueError('Invalid unloaded motion event schema')
    stamp = event['host_time']
    if not all(finite(v) for v in (stamp, event['relative_time'], now)) or \
            not go+BEGIN <= stamp < go+END or not stamp <= now <= stamp+DEADLINE or \
            event['relative_time'] != stamp-go:
        raise ValueError('Motion event outside fixed window or deadline')
    return stamp


class Witness:
    """Verify the selected packet IDs using this observer's own arrivals."""
    def __init__(self, go_time, *, direction_c=1, windows=WINDOWS):
        self.detector = Trigger(go_time, direction_c=direction_c, windows=windows)

    def observe(self, observation, *, select_event=True):
        return self.detector.observe(observation, select_event=select_event)

    def verify(self, event, now):
        stamp = event_clock(event, self.detector.go_time, now)
        if type(event['axes']) is not dict or set(event['axes']) != {'1', '2', '3'}:
            raise ValueError('All three motion axes required')
        selected, arrivals, acquisitions = {}, [], []
        pending = False
        for axis in (1, 2, 3):
            claim = event['axes'][str(axis)]
            if type(claim) is not dict or set(claim) != {'last_feedback_count', 'latest_receive_time', 'latest_host_time', 'windows'}:
                raise ValueError('Invalid axis claim schema')
            last = claim['last_feedback_count']
            if type(last) is not int or last <= 0 or not all(finite(claim[k]) for k in ('latest_receive_time', 'latest_host_time')) or \
                    not 0 <= stamp-claim['latest_receive_time'] <= .020 or \
                    not claim['latest_receive_time'] <= claim['latest_host_time'] <= stamp or \
                    stamp-claim['latest_host_time'] > .008:
                raise ValueError('Invalid latest motion packet claim')
            if type(claim['windows']) is not dict or set(claim['windows']) != {str(duration) for duration, _, _ in self.detector.windows}:
                raise ValueError('Exactly the bound motion windows required')
            arrivals.append(claim['latest_host_time'])
            acquisitions.append(claim['latest_receive_time'])
            history = self.detector.histories[axis]
            indexed = {p.sequence: p for p in history}
            windows = {}
            for duration, needed, minimum_samples in self.detector.windows:
                w = claim['windows'][str(duration)]
                if type(w) is not dict or set(w) != {'first_feedback_count', 'samples', 'first_receive_time', 'last_receive_time', 'directed_bins'}:
                    raise ValueError('Invalid motion interval schema')
                first, count = w['first_feedback_count'], w['samples']
                if type(first) is not int or first <= 0 or type(count) is not int or not minimum_samples <= count <= 128 or \
                        last-first+1 != count or not all(finite(w[k]) for k in ('first_receive_time', 'last_receive_time', 'directed_bins')):
                    raise ValueError('Invalid selected interval')
                if not stamp-duration <= w['first_receive_time'] <= stamp-duration+.004 or \
                        not w['first_receive_time'] < w['last_receive_time'] <= stamp or \
                        w['last_receive_time'] != claim['latest_receive_time'] or w['directed_bins'] < needed-1e-6:
                    raise ValueError('Claimed motion interval outside decision window')
                if not history or history[-1].sequence < last:
                    pending = True
                    continue
                packets = [indexed.get(i) for i in range(first, last+1)]
                if any(p is None for p in packets):
                    raise ValueError('Independent motion packet interval missing')
                if any(not p.absolute_valid or not p.target_active or p.arrival_time > now for p in packets):
                    raise ValueError('Independent motion packet inactive or not arrived')
                if packets[0].receive_time != w['first_receive_time'] or packets[-1].receive_time != w['last_receive_time'] or \
                        any(not 0 < b.receive_time-a.receive_time <= .02 for a, b in zip(packets, packets[1:])):
                    raise ValueError('Independent acquisition times differ')
                bins = (packets[-1].position-packets[0].position)*self.detector.direction_c*(1 if axis == 3 else -1)/POSITION_BIN
                if bins != w['directed_bins']:
                    raise ValueError('Independent movement differs')
                windows[str(duration)] = dict(first_sequence=first, last_sequence=last,
                    independent_last_arrival=max(p.arrival_time for p in packets), directed_bins=bins)
            selected[str(axis)] = windows
        if max(arrivals) != stamp or max(acquisitions)-min(acquisitions) > .005:
            raise ValueError('Event clock or axis acquisition skew differs')
        if pending:
            return None
        return dict(protocol=PROTOCOL, motion_witness=True, event=copy.deepcopy(event), verified_at=now, packets=selected)


class ReleaseBinding:
    def __init__(self, go_time, face='unloaded', *, direction_c=1, windows=WINDOWS):
        if face != 'unloaded':
            raise ValueError('Explicit unloaded release required')
        self.witness = Witness(go_time, direction_c=direction_c, windows=windows)
        self.go_time = go_time
        self.proposal = self.proposal_arrival = self.verified = None
        self.first_transition = self.failure = None
        self.last_clock = go_time
        self.fallback = False

    @property
    def event_time(self):
        return self.proposal['host_time'] if self.proposal is not None else self.go_time+LIMIT if self.fallback else None

    @property
    def plan_end(self):
        return self.event_time if self.event_time is not None else self.go_time+LIMIT

    def fail(self, message):
        self.failure = self.failure or message
        raise ValueError(self.failure)

    def tick(self, now):
        if self.failure:
            raise ValueError(self.failure)
        if not finite(now) or now < self.last_clock:
            self.fail('Invalid moving release binding clock')
        self.last_clock = now
        if self.proposal is None:
            if self.first_transition is not None and not self.fallback and now > self.first_transition+DEADLINE:
                self.fail('Unbound source transition exceeded4ms')
            if now >= self.go_time+LIMIT:
                if self.first_transition is not None and self.first_transition < self.go_time+LIMIT:
                    self.fail('Early transition cannot become clock fallback')
                self.fallback = True
                self.verified = dict(protocol=PROTOCOL, motion_witness=False, started=self.go_time, endpoint=self.go_time+LIMIT)
                if now > self.go_time+LIMIT+DEADLINE and self.first_transition is None:
                    self.fail('No source transition by fixed latest endpoint+4ms')
        elif self.verified is None:
            if now > self.event_time+DEADLINE:
                self.fail('Independent motion evidence missing by event+4ms')
            try:
                self.verified = self.witness.verify(self.proposal, now)
            except ValueError as error:
                self.fail(str(error))
        return self.verified

    def transition(self, now):
        self.tick(now)
        if self.event_time is None and not self.go_time+BEGIN <= now < self.go_time+END+DEADLINE:
            self.fail('Unbound transition outside motion window')
        if self.first_transition is None:
            if self.event_time is not None and not self.event_time <= now <= self.event_time+DEADLINE:
                self.fail('Source transition outside selected endpoint+4ms')
            self.first_transition = now

    def propose(self, event, now):
        self.tick(now)
        if self.proposal is not None or self.fallback:
            self.fail('Repeated or post-fallback motion proposal')
        try:
            stamp = event_clock(event, self.go_time, now)
            if self.first_transition is not None and stamp > self.first_transition:
                raise ValueError('Motion proposal follows source transition')
            proof = self.witness.verify(event, now)
        except ValueError as error:
            self.fail(str(error))
        self.proposal = copy.deepcopy(event)
        self.proposal_arrival = now
        self.verified = proof
        return proof

    def report(self):
        return copy.deepcopy(dict(protocol=PROTOCOL, proposal=self.proposal, proposal_arrival=self.proposal_arrival,
            verified=self.verified, first_transition=self.first_transition, event_time=self.event_time,
            fallback=self.fallback, failure=self.failure))
