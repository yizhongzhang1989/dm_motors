"""Offline reference for one bounded P164 withdrawal protocol; no motor/ROS IO.

Targets come only from the SHA-bound canonical plan. Progress may pause after
15 s, never catches up, and has one nonrenewable 5.9 s pause allowance. This
module does not replace the original C++ publication guard or prove real-time
delivery. Witness inputs must come from each observer's own raw subscription.
"""
from collections import OrderedDict
from dataclasses import dataclass
import csv
import hashlib
import io
import math
import re

from positive_full_cycle35_p164 import target_at, ENTRY_MIN, ENTRY_MAX

TICK = 2_000_000
WITHDRAW = 15_000_000_000
END = 26_000_000_000
PAUSE = 5_900_000_000
HARD_END = 32_000_000_000
FRESH = 6_000_000
UPDATE = 20_000_000
KEYS = ('position', 'velocity', 'kp', 'kd', 'torque')
PROTOCOL = 'same_plan_p164_progress32_v1'


def require(ok, message):
    if not ok:
        raise ValueError(message)


def integer(x, positive=False):
    return type(x) is int and (x > 0 if positive else x >= 0)


@dataclass(frozen=True)
class Binding:
    epoch: int
    token: str
    source: str
    go_ns: int
    first_sequence: int
    plan_sha: str

    def __post_init__(self):
        require(all(integer(x, True) for x in
                    (self.epoch, self.go_ns, self.first_sequence)), 'Binding integer')
        require(all(type(s) is str and re.fullmatch(r'[A-Za-z0-9_/.\-]{1,128}', s)
                    for s in (self.token, self.source)), 'Binding identity')
        require(type(self.plan_sha) is str and re.fullmatch(r'[0-9a-f]{64}', self.plan_sha),
                'Binding plan SHA')


class Plan:
    def __init__(self, content, expected_sha, anchor, clearance):
        require(type(content) is bytes and hashlib.sha256(content).hexdigest() == expected_sha,
                'Immutable plan hash differs')
        require(type(anchor) is int and type(clearance) in (float, int)
                and math.isfinite(clearance) and ENTRY_MIN <= clearance <= ENTRY_MAX,
                'Original far-entry plan geometry required')
        rows = list(csv.DictReader(io.StringIO(content.decode('ascii'))))
        require(len(rows) == 13001, 'Full canonical plan required')
        targets = []
        for i, row in enumerate(rows):
            v = tuple(float(row[k]) for k in KEYS)
            require(float(row['time']) == i / 500 and row['axis'] == '3'
                    and v == tuple(target_at(i, anchor, clearance)[k] for k in KEYS),
                    'Canonical plan/grid/gains changed')
            targets.append(v)
        self.sha, self.targets = expected_sha, tuple(targets)
        self.anchor, self.clearance = anchor, clearance


@dataclass(frozen=True)
class Raw:
    epoch: int
    frame_ns: int
    data: bytes

    def decode(self, now_ns, epoch):
        require(integer(now_ns, True) and integer(self.frame_ns, True)
                and self.epoch == epoch and type(self.epoch) is int,
                'Raw epoch/clock differs')
        require(0 <= now_ns - self.frame_ns < FRESH, 'Raw freshness')
        d = self.data
        require(type(d) is bytes and len(d) == 8 and d[0] == 0x13
                and max(d[6], d[7]) < 48, 'Raw status/format/thermal boundary')
        q = ((d[1] << 8) | d[2]) * 25. / 65535 - 12.5
        v = ((d[3] << 4) | (d[4] >> 4)) * 100. / 4095 - 50.
        require(abs(v) <= .5, 'Original raw speed boundary')
        return q, v


def bound(target, q, v, age_ns):
    """Conservative double reference, NOT bit-equivalence to C++ long double.

    A 1e-12 additive arithmetic reserve is stricter than the original .70 rule.
    Actual source integration must still call the original C++ signed guard.
    """
    p, desired_v, kp, kd, ff = target
    require(all(math.isfinite(x) for x in (*target, q, v)) and 0 <= age_ns < FRESH,
            'Nonfinite or stale bound input')
    ep, ev = p - q, desired_v - v
    uncertainty = ((kp + 500 / 4095) * (25 / 65535 + .5 * age_ns * 1e-9)
                   + (kd + 5 / 4095) * 100 / 4095 + 500 / 4095 * abs(ep)
                   + 5 / 4095 * abs(ev) + 20 / 4095)
    return math.nextafter(abs(kp * ep + kd * ev + ff) + uncertainty + 1e-12, math.inf)


@dataclass(frozen=True)
class Receipt:
    binding: Binding
    sequence: int
    checked_ns: int
    frame_ns: int
    phase_ns: int
    index: int
    pause_ns: int
    target: tuple

    def __post_init__(self):
        require(type(self.binding) is Binding and all(integer(x) for x in
                (self.sequence, self.checked_ns, self.frame_ns, self.phase_ns,
                 self.index, self.pause_ns)) and self.sequence > 0
                and type(self.target) is tuple and len(self.target) == 5
                and all(type(x) in (float, int) and math.isfinite(x) for x in self.target),
                'Receipt exact types/finite values')


class Progress:
    def __init__(self, plan, binding):
        require(plan.sha == binding.plan_sha, 'Progress plan binding differs')
        self.plan, self.binding = plan, binding
        self.last = None
        self.last_raw = None
        self.terminal = False

    def preview(self, raw, checked_ns):
        require(not self.terminal, 'Progress already terminal')
        q, v = raw.decode(checked_ns, self.binding.epoch)
        wall = checked_ns - self.binding.go_ns
        require(0 <= wall < HARD_END, 'Independent hard endpoint')
        last = self.last
        if last is None:
            require(wall < UPDATE, 'First progress too late')
            phase = wall
            sequence = self.binding.first_sequence
        else:
            dt = checked_ns - last.checked_ns
            require(0 < dt < UPDATE, 'Progress clock/gap')
            require(raw.frame_ns >= self.last_raw.frame_ns and
                    (raw.frame_ns != self.last_raw.frame_ns or raw == self.last_raw),
                    'Raw chronology or reused bytes changed')
            phase = min(END, last.phase_ns + dt)
            sequence = last.sequence + 1
        # Prefix remains exact wall-clock plan; only withdrawal is governed.
        require(wall < WITHDRAW or last is not None, 'Missing original prefix')
        if wall < WITHDRAW:
            phase = wall
            index = phase // TICK
            require(bound(self.plan.targets[index], q, v, checked_ns - raw.frame_ns) <= .70,
                    'Original prefix publication boundary')
        else:
            # Holding the last sent reference must itself remain admissible.
            require(bound(last.target, q, v, FRESH - 1) <= .70,
                    'Held reference inadmissible; STOP required')
            first = last.phase_ns // TICK
            index = min(12999, phase // TICK)
            require(index - first <= UPDATE // TICK, 'Unbounded index search')
            while index > min(first, 12999) and bound(self.plan.targets[index], q, v, FRESH - 1) > .70:
                index -= 1
            require(bound(self.plan.targets[index], q, v, FRESH - 1) <= .70,
                    'No admissible original target')
            if index != min(12999, phase // TICK):
                phase = min(phase, (index + 1) * TICK - 1)
            require(phase >= last.phase_ns, 'Progress reversal')
        pause = wall - phase
        require(0 <= pause <= PAUSE, 'Nonrenewable pause budget exhausted')
        return Receipt(self.binding, sequence, checked_ns, raw.frame_ns,
                       phase, index, pause, self.plan.targets[index])

    def commit(self, raw, receipt, publish_before_ns, publish_after_ns):
        # State changes only after the actual successful publication interval.
        require(receipt == self.preview(raw, receipt.checked_ns), 'Receipt does not reproduce selection')
        require(all(integer(t, True) for t in (publish_before_ns, publish_after_ns))
                and receipt.checked_ns <= publish_before_ns <= publish_after_ns
                and publish_after_ns < self.binding.go_ns + HARD_END
                and publish_after_ns - raw.frame_ns < FRESH,
                'Publication interval/freshness/endpoint boundary')
        q, v = raw.decode(publish_after_ns, self.binding.epoch)
        require(bound(receipt.target, q, v, publish_after_ns - raw.frame_ns) <= .70,
                'Final publication boundary')
        self.last, self.last_raw = receipt, raw

    def stop(self):
        self.terminal = True


class Witness:
    """Own raw cache plus exact independently observed target/clock interval.

    There is no source-provided 'passed' flag. Caller obtains publication clock
    bounds from the existing source_clock_interval proof, never receipt clocks.
    This reference is offline; DDS ordering and finite callback joins are still
    required before it can become a runtime monitor adapter.
    """
    def __init__(self, plan, binding):
        self.progress = Progress(plan, binding)
        self.raws = OrderedDict()
        self.failed = None

    def observe_raw(self, raw):
        require(not self.failed, 'Witness terminal failure')
        try:
            require(type(raw) is Raw and raw.epoch == self.progress.binding.epoch
                    and integer(raw.frame_ns, True), 'Independent raw binding differs')
            if raw.frame_ns in self.raws:
                require(self.raws[raw.frame_ns] == raw, 'Independent raw bytes changed')
            else:
                self.raws[raw.frame_ns] = raw
                if len(self.raws) > 256:
                    self.raws.popitem(last=False)
        except ValueError as error:
            self.failed = str(error)
            self.progress.stop()
            raise

    def observe_target(self, receipt, target, publication_interval):
        require(not self.failed, 'Witness terminal failure')
        try:
            b = self.progress.binding
            require(type(receipt) is Receipt and receipt.binding == b,
                    'Receipt plan/epoch/token/source/start differs')
            require(set(target) == {'source', 'sequence', 'request_id', 'valid_for',
                    'hold_until_lease_expiry', 'mode', *KEYS}, 'Observed target schema')
            require(target['source'] == b.source and type(target['sequence']) is int
                    and target['sequence'] == receipt.sequence
                    and type(target['request_id']) is int and target['request_id'] == receipt.sequence
                    and target['valid_for'] == .05 and target['hold_until_lease_expiry'] is False
                    and type(target['mode']) is int and target['mode'] == 1
                    and all(type(target[k]) in (float, int) and math.isfinite(target[k]) for k in KEYS)
                    and tuple(target[k] for k in KEYS) == receipt.target,
                    'Independent target identity/value differs')
            require(receipt.frame_ns in self.raws, 'Raw frame not independently observed')
            raw = self.raws[receipt.frame_ns]
            require(len(publication_interval) == 2, 'Independent publication clock interval')
            self.progress.commit(raw, receipt, *publication_interval)
        except (ValueError, KeyError, TypeError) as error:
            self.failed = str(error)
            self.progress.stop()
            raise


class EndpointReference:
    """Executable clock contract, not the broker or a normal-release proof.

    An earlier endpoint can be committed once. It can only shorten an already
    registered GO+32s hard deadline. Caller must separately prove authenticated
    route and first held/free/motion evidence in BOTH independent consumers.
    """
    def __init__(self, binding, registered_ns):
        require(integer(registered_ns, True) and 20_000_000 <= binding.go_ns - registered_ns <= 200_000_000,
                'Endpoint registration lead')
        self.binding = binding
        self.hard_ns = self.endpoint_ns = binding.go_ns + HARD_END
        self.last_ns = registered_ns
        self.commit_record = None
        self.phase = 'armed'

    def clock(self, now_ns):
        if not integer(now_ns, True) or now_ns < self.last_ns:
            self.phase = 'fault'
            raise ValueError('Endpoint monotonic clock')
        self.last_ns = now_ns

    def commit(self, binding, sequence, sent_ns, endpoint_ns, now_ns):
        self.clock(now_ns)
        require(self.phase == 'armed' and binding == self.binding and sequence == 2,
                'Endpoint commit identity/state/sequence')
        record = (binding, sequence, sent_ns, endpoint_ns)
        if self.commit_record is not None:
            require(record == self.commit_record and now_ns < self.endpoint_ns,
                    'Endpoint commit replacement/rearm')
            return
        require(integer(sent_ns, True) and 0 <= now_ns - sent_ns < 20_000_000
                and integer(endpoint_ns, True)
                and self.binding.go_ns + END <= now_ns
                and 20_000_000 <= endpoint_ns - now_ns <= 100_000_000
                and endpoint_ns <= self.hard_ns,
                'Endpoint commit age/lead/earliest/hard cap')
        self.commit_record, self.endpoint_ns = record, endpoint_ns

    def poll(self, now_ns):
        self.clock(now_ns)
        if self.phase in ('cancelled', 'written'):
            return 'none'
        if now_ns > self.endpoint_ns + 4_000_000 or self.phase == 'fault':
            self.phase = 'fault'
            return 'STOP'
        if self.phase == 'armed' and now_ns >= self.endpoint_ns:
            self.phase = 'pending'
            return 'write_scheduled_zero'
        return 'none'

    def written(self, completed_ns):
        self.clock(completed_ns)
        require(self.phase == 'pending' and self.endpoint_ns <= completed_ns <= self.endpoint_ns + 4_000_000,
                'Actual scheduled zero completion absent/late')
        self.phase = 'written'
        return dict(normal_protocol_commit=self.commit_record is not None,
                    completed_ns=completed_ns, normal_release_qualified=False)

    def cancel(self):
        self.phase = 'cancelled'
