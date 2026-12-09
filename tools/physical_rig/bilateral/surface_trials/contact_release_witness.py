"""Independent packet witness and bounded binding of a moving release event.

Pure evidence only. No motor I/O, limit exemptions, or STOP authority. The
supervisors must keep checking all original raw and typed safety conditions.
"""
from collections import deque
import copy
import math

from contact_release_trigger import MovingUnloadTrigger, POSITION_BIN


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def event_clock(event, go_time, now):
    if type(event) is not dict or set(event) != {'host_time', 'relative_time', 'clearance_mrad', 'axes'}:
        raise ValueError('Invalid release event schema')
    stamp = event['host_time']
    if not all(finite(v) for v in (stamp, event['relative_time'], event['clearance_mrad'], now)):
        raise ValueError('Invalid release event number')
    if not go_time + 8 <= stamp < go_time + 25.9 or not stamp <= now <= stamp + .004:
        raise ValueError('Release event outside fixed window/deadline')
    if event['relative_time'] != stamp - go_time:
        raise ValueError('Release event epoch differs')
    return stamp


class MotionWitness:
    """Match a parent's first-event description against this observer's packets.

    A packet may arrive at this independent observer after the parent trigger,
    but must have been acquired before it and arrive by trigger+4 ms. Parent
    callback times are claims from the separately bound parent implementation;
    they are never substituted for this observer's own arrival times.
    """
    def __init__(self, go_time, face):
        self.detector = MovingUnloadTrigger(go_time, face)
        self.histories = {axis: deque(maxlen=128) for axis in (1, 2, 3)}
        self.near = None

    def observe(self, observation):
        event = self.detector.observe(observation)  # Validate before caching.
        self.histories[observation.axis].append(observation)
        if self.near is None and observation.axis == 2 and observation.absolute_valid and observation.target_active:
            if observation.receive_time >= self.detector.go_time and self.detector.sign * (observation.position - self.detector.boundary) <= 2 * POSITION_BIN:
                self.near = observation
        return event

    def verify(self, event, now):
        stamp = event_clock(event, self.detector.go_time, now)
        if type(event['axes']) is not dict or set(event['axes']) != {'1', '2', '3'}:
            raise ValueError('Release witness needs all three axes')
        keys = {'samples', 'delta_mrad', 'last_age_ms', 'last_feedback_count', 'latest_host_time'}
        selected, claims = {}, []
        pending = False
        for axis in (1, 2, 3):
            claim = event['axes'][str(axis)]
            if type(claim) is not dict or set(claim) != keys:
                raise ValueError('Invalid axis witness schema')
            count, last = claim['samples'], claim['last_feedback_count']
            if type(count) is not int or not 5 <= count <= 64 or type(last) is not int or last < count:
                raise ValueError('Invalid selected packet interval')
            if not all(finite(claim[k]) for k in ('delta_mrad', 'last_age_ms', 'latest_host_time')):
                raise ValueError('Invalid axis witness number')
            if not 0 <= claim['last_age_ms'] < 20 or claim['latest_host_time'] > stamp:
                raise ValueError('Parent witness uses a future/stale packet')
            claims.append(claim['latest_host_time'])
            first = last - count + 1
            history = self.histories[axis]
            packets = [p for p in history if first <= p.sequence <= last]
            if len(packets) != count:
                if not history or history[-1].sequence < last:
                    pending = True
                    continue
                raise ValueError('Independent packet interval missing or gapped')
            if [p.sequence for p in packets] != list(range(first, last + 1)):
                raise ValueError('Independent packet order differs')
            if any(not p.absolute_valid or not p.target_active or p.arrival_time > now for p in packets):
                raise ValueError('Independent packet invalid, inactive or not yet arrived')
            if not stamp - .020 <= packets[0].receive_time <= stamp - .015 or not 0 <= stamp - packets[-1].receive_time < .020:
                raise ValueError('Independent motion history outside20ms window')
            if any(not 0 < b.receive_time - a.receive_time < .020 for a, b in zip(packets, packets[1:])):
                raise ValueError('Independent acquisition time gap/order differs')
            delta = packets[-1].position - packets[0].position
            direction = self.detector.sign if axis in (1, 2) else -self.detector.sign
            if direction * delta < POSITION_BIN - 1e-8:
                raise ValueError('Independent inward motion absent')
            if claim['delta_mrad'] != delta * 1000 or claim['last_age_ms'] != (stamp - packets[-1].receive_time) * 1000:
                raise ValueError('Independent motion values differ from event')
            if claim['latest_host_time'] < packets[-1].receive_time:
                raise ValueError('Parent claims packet arrival before acquisition')
            selected[str(axis)] = dict(first_sequence=first, last_sequence=last,
                first_receive_time=packets[0].receive_time, last_receive_time=packets[-1].receive_time,
                independent_last_arrival=max(p.arrival_time for p in packets))
        if max(claims) != stamp:
            raise ValueError('Event clock is not a triggering packet callback')
        if self.near is None:
            return None
        if self.near.receive_time > stamp or self.near.arrival_time > now:
            raise ValueError('Geometric proximity witness is from the future')
        if pending:
            return None
        last_b = next(p for p in reversed(self.histories[2]) if p.sequence == event['axes']['2']['last_feedback_count'])
        clearance = self.detector.sign * (last_b.position - self.detector.boundary)
        if clearance < 2 * POSITION_BIN or event['clearance_mrad'] != clearance * 1000:
            raise ValueError('Independent clearance differs from event')
        return dict(event=copy.deepcopy(event), verified_at=now, packets=selected,
                    prior_near_sequence=self.near.sequence, prior_near_receive_time=self.near.receive_time,
                    prior_near_arrival=self.near.arrival_time)


class ReleaseBinding:
    """One event proposal, no renewable deadlines or post-failure recovery.

    A source-specific transition can arrive before its event notification. It
    may await that notification for at most4 ms. A later proposal must satisfy
    its own earlier event+4ms deadline and precede the observed transition.
    Pending evidence never authorizes C disable or successful completion.
    """
    def __init__(self, go_time, face):
        self.witness = MotionWitness(go_time, face)
        self.proposal = self.proposal_arrival = self.verified = None
        self.first_transition = None
        self.failure = None
        self.last_clock = go_time

    @property
    def event_time(self):
        return None if self.proposal is None else self.proposal['host_time']

    @property
    def plan_end(self):
        return self.witness.detector.go_time + 25.9 if self.event_time is None else self.event_time

    def fail(self, message):
        self.failure = self.failure or message
        raise ValueError(self.failure)

    def transition(self, now):
        self.tick(now)
        go = self.witness.detector.go_time
        if self.event_time is None and not go + 8 <= now < go + 25.9:
            self.fail('Unbound source transition outside unload window')
        if self.first_transition is None:
            if self.event_time is not None and not self.event_time <= now <= self.event_time + .004:
                self.fail('First source transition outside event+4ms')
            self.first_transition = now

    def propose(self, event, now):
        self.tick(now)
        if self.proposal is not None:
            self.fail('Repeated release proposal')
        try:
            stamp = event_clock(event, self.witness.detector.go_time, now)
            if self.first_transition is not None and stamp > self.first_transition:
                raise ValueError('Release event occurred after observed source transition')
            proof = self.witness.verify(event, now)
        except ValueError as error:
            self.fail(str(error))
        self.proposal = copy.deepcopy(event)
        self.proposal_arrival = now
        self.verified = proof
        return proof

    def tick(self, now):
        if self.failure:
            raise ValueError(self.failure)
        if not finite(now) or now < self.last_clock:
            self.fail('Invalid release binding clock')
        self.last_clock = now
        if self.proposal is None:
            if now >= self.witness.detector.go_time + 25.9:
                self.fail('No moving-release event by fixed25.9s bound')
            if self.first_transition is not None and now > self.first_transition + .004:
                self.fail('Source transition lacks event notification within4ms')
        elif self.verified is None:
            if now > self.event_time + .004:
                self.fail('Independent release packets absent by event+4ms')
            try:
                self.verified = self.witness.verify(self.proposal, now)
            except ValueError as error:
                self.fail(str(error))
        return self.verified

    def report(self):
        return copy.deepcopy(dict(proposal=self.proposal, proposal_arrival=self.proposal_arrival,
                                  verified=self.verified, first_transition=self.first_transition,
                                  failure=self.failure))
