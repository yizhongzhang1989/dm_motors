"""Bounded, per-observer bridge from C26 callbacks to exact withdrawal proof.

No ROS or motor I/O. Deferred targets/TX are obligations, not accepted evidence.
The caller retains all source, ownership, zero/FD and lifecycle guards.
"""
from collections import OrderedDict, deque
import math
import time

from withdrawal_observer_proof import WithdrawalObserverProof, terminal_errors
from withdrawal_receipt_verifier import require


def codes(target):
    return (int((target['position']+12.5)/25*65535),
            int((target['velocity']+50)/100*4095),
            int(target['kp']/500*4095), int(target['kd']/5*4095),
            int((target['torque']+10)/20*4095))


def target_publication_interval(row):
    # Targets retain their original50ms lifetime. The separate source-NEUTRAL
    # clock helper uses20ms and must not silently shorten target validity.
    stamp, current, before, after = (row[k] for k in (
        'source_stamp_ns', 'source_now_ns', 'source_clock_before_ns', 'source_clock_after_ns'))
    require(all(type(v) is int and v > 0 for v in (stamp, current, before, after)),
            'Invalid target paired clock fields')
    age = current-stamp
    # Scheduling can interrupt the paired read. Retain the whole uncertainty
    # interval: upper<=TX<lower+50ms below becomes stricter as it widens.
    # No extra50us NEUTRAL-specific cap applies to ordinary targets.
    require(0 <= age and 0 <= after-before and age+after-before < 50_000_000,
            'Target publication clock/validity boundary')
    return dict(lower=(before-age)*1e-9, upper=(after-age)*1e-9,
                uncertainty_ns=after-before)


class WithdrawalSupervisionBridge:
    TARGET_LIMIT = 256
    RAW_LIMIT = 256
    WIRE_LIMIT = 32

    def __init__(self, config, static_allowed, publication_interval, *,
                 evidence_seconds, read_clock=time.monotonic):
        require(evidence_seconds in (.008, .020), 'Explicit bound observer role required')
        self.config = dict(config)
        self.static_allowed = static_allowed
        self.publication_interval = publication_interval
        self.evidence_seconds = evidence_seconds
        self.read_clock = read_clock
        self.proof = None
        self.go = None
        self.failure = None
        self.clock = 0.
        self.last_sequence = self.last_raw_ns = self.last_wire_ns = 0
        self.pre_targets = []
        self.pre_raws = deque()
        self.targets = OrderedDict()
        self.wires = deque()
        self.verified_wires = self.deferred_wires = self.static_targets = 0
        self.max_wire_pending = self.max_wire_delay = 0
        self.last_wire_match = None
        self.wire_history = deque(maxlen=128)
        self.last_target_clock = None

    def _need(self, ok, reason):
        if not ok:
            self.failure = self.failure or reason
            raise ValueError(self.failure)

    def _clock(self, now):
        self._need(self.failure is None, self.failure or 'Bridge failed')
        self._need(math.isfinite(now) and now >= self.clock, 'Bridge callback clock regression')
        self.clock = now

    def _after_observation(self, now):
        # A complete supervisor iteration can be longer than the remaining
        # observer deadline. Join after installing either dependency, retaining
        # the same bounded four-record poll and the original tick watchdog.
        if self.proof is not None and now >= self.go+15.5:
            return self.poll(self.read_clock())
        # Static targets can also arrive after their TX callback. Resolve the
        # obligation at evidence arrival, before unrelated loop work consumes
        # the remaining8/20ms. Check the actual clock and never revive expiry.
        if self.wires:
            now = self.read_clock()
            self._clock(now)
            self._resolve_wires(now)
        return []

    @terminal_errors
    def bind(self, go, now):
        self._clock(now)
        self._need(self.proof is None and math.isfinite(go) and now < go,
                   'One pre-GO withdrawal binding required')
        c = self.config
        self.proof = WithdrawalObserverProof(c['journal'], c['expected'], c['library']['path'],
                                         c['library']['sha256'], go, evidence_seconds=self.evidence_seconds,
                                         read_clock=self.read_clock)
        self.go = go
        events = [(at, 'target', row) for row, at in self.pre_targets]
        events += [(at, 'raw', (ns, data, epoch)) for ns, data, at, epoch in self.pre_raws]
        for at, kind, value in sorted(events, key=lambda x: x[0]):
            if kind == 'target':
                self.proof.target(value, at)
            else:
                ns, data, epoch = value
                self.proof.raw(ns, data, at, epoch)
        self.pre_targets.clear()
        self.pre_raws.clear()

    @terminal_errors
    def raw(self, frame_ns, data, now, epoch):
        self._clock(now)
        data = bytes(data)
        self._need(type(frame_ns) is int and frame_ns > self.last_raw_ns and
                   0 <= now-frame_ns*1e-9 < .1, 'Bridge raw chronology/freshness')
        self._need(epoch == self.config['expected']['epoch'] and len(data) == 8 and
                   data[0] in (3, 0x13) and max(data[6:]) < 48,
                   'Bridge raw identity/status/epoch/thermal boundary')
        self.last_raw_ns = frame_ns
        if self.proof is not None:
            self.proof.raw(frame_ns, data, now, epoch)
        else:
            self.pre_raws.append((frame_ns, data, now, epoch))
            while self.pre_raws and self.pre_raws[0][0]*1e-9 < now-.1:
                self.pre_raws.popleft()
            self._need(len(self.pre_raws) <= self.RAW_LIMIT, 'Pre-GO raw storage exhausted')
        self._after_observation(now)

    @terminal_errors
    def target(self, row, now):
        self._clock(now)
        seq, t = row['sequence'], row['target']
        self._need(type(seq) is int and seq == self.last_sequence+1,
                   'Bridge target sequence gap/replay')
        self._need(row['client_id'] == self.config['expected']['source'] and
                   row['request_id'] == seq and row['token'] == '' and
                   row['valid_for'] == .05 and row['hold_until_lease_expiry'] is False and
                   t['mode'] == 1 and all(math.isfinite(t[k]) for k in
                   ('position', 'velocity', 'kp', 'kd', 'torque')), 'Bridge target envelope')
        self.last_target_clock = dict(sequence=seq, observed=now, **{k: row.get(k) for k in (
            'source_stamp_ns', 'source_now_ns', 'source_clock_before_ns', 'source_clock_after_ns')})
        interval = self.publication_interval(row)
        self._need(interval['lower'] <= interval['upper'] <= now,
                   'Target publication interval after observation')
        flat = dict(t, source=row['client_id'], request_id=seq, sequence=seq,
                    token='', valid_for=.05, hold_until_lease_expiry=False,
                    publication_lower=interval['lower'], publication_upper=interval['upper'])
        static = self.go is None or interval['upper'] < self.go+15.5
        if static:
            self._need(self.static_allowed(t), 'Prefix target outside exact static plan')
            self.static_targets += 1
        self.last_sequence = seq
        self.targets[seq] = dict(row=flat, interval=interval, observed=now,
                                 static=static, codes=codes(t))
        # Keep actual observed prefix targets through their original validity;
        # pending handoff targets cannot be discarded to satisfy the bound.
        while self.targets:
            old = next(iter(self.targets.values()))
            if not old['static'] or now < old['interval']['lower']+.05+self.evidence_seconds:
                break
            self.targets.popitem(last=False)
        self._need(len(self.targets) <= self.TARGET_LIMIT, 'Bridge target storage exhausted')
        if self.proof is None:
            self.pre_targets.append((flat, now))
            self._need(len(self.pre_targets) <= self.TARGET_LIMIT, 'Pre-GO target history exhausted')
        else:
            self.proof.target(flat, now)
        self._after_observation(now)
        retained = self.targets.get(seq)
        if retained is not None and retained['static']:
            return 'verified_prefix'
        if self.proof is not None and self.proof.first_sequence is not None and \
                self.proof.first_sequence <= seq < self.proof.first_sequence+self.proof.count:
            return 'verified'
        return 'pending'

    def _candidates(self, item):
        stamp = item['ns']*1e-9
        static = tuple(seq for seq, t in self.targets.items() if t['static'] and
                       t['codes'] == item['codes'] and
                       t['interval']['upper'] <= stamp < t['interval']['lower']+.05)
        dynamic = () if self.proof is None else tuple(r['sequence'] for r in self.proof.recent
                   if r['codes'] == item['codes'] and
                   r['publish_before'] <= stamp < r['publish_before']+.05)
        return tuple(sorted(set(static+dynamic)))

    def _resolve_wires(self, now):
        pending = deque()
        for item in self.wires:
            self._need(now < item['deadline'], 'Unmatched C TX evidence deadline')
            candidates = self._candidates(item)
            if not candidates:
                pending.append(item)
                continue
            self.verified_wires += 1
            self.max_wire_delay = max(self.max_wire_delay, now-item['observed'])
            self.last_wire_match = dict(frame_ns=item['ns'], candidates=candidates,
                                       verified_at=now, observed_at=item['observed'])
            self.wire_history.append(self.last_wire_match)
        self.wires = pending

    @terminal_errors
    def wire(self, frame_ns, native_codes, now):
        self._clock(now)
        self._need(type(frame_ns) is int and frame_ns > self.last_wire_ns and
                   0 <= now-frame_ns*1e-9 < .1, 'Bridge TX chronology/freshness')
        self._need(self.go is None or frame_ns*1e-9 < self.go+26.,
                   'Nonzero C TX at/after fixed endpoint')
        self.last_wire_ns = frame_ns
        item = dict(ns=frame_ns, codes=tuple(native_codes), observed=now,
                    deadline=now+self.evidence_seconds)
        # Receipt proof uses a separate fixed source-preview deadline.
        # This queue joins independently observed TX/target callback order.
        self.wires.append(item)
        self._need(len(self.wires) <= self.WIRE_LIMIT, 'Unmatched C TX storage exhausted')
        self.max_wire_pending = max(self.max_wire_pending, len(self.wires))
        self._resolve_wires(now)
        pending = item in self.wires
        self.deferred_wires += pending
        return 'pending' if pending else 'verified'

    @terminal_errors
    def poll(self, now):
        self._clock(now)
        accepted = []
        if self.proof is not None:
            accepted = self.proof.poll(now)
            now = self.read_clock()
            self._clock(now)
            boundary = self.proof.first_sequence
            if boundary is not None:
                for seq, t in self.targets.items():
                    if seq < boundary and not t['static']:
                        self._need(self.static_allowed(t['row']), 'Late prefix outside exact static plan')
                        t['static'] = True
                        self.static_targets += 1
                    self._need(seq < boundary or not t['static'],
                               'Dynamic receipt contradicts prefix publication clock')
            for item in accepted:
                self._need(item['sequence'] in self.targets, 'Missing bridge dynamic target')
                del self.targets[item['sequence']]
        self._resolve_wires(now)
        return accepted

    @terminal_errors
    def finish(self, now):
        self.poll(now)
        self._need(not self.wires, 'Unresolved terminal C TX')
        if self.proof is not None:
            self.proof.finish(self.read_clock())
        return self.report()

    def report(self):
        pending = None
        if self.proof is not None and self.proof.pending_prefix is not None:
            seq, _, _, _, ns = self.proof.pending_prefix[:5]
            raw = self.proof.raws.get(ns)
            target = self.proof.targets.get(seq)
            pending = dict(sequence=seq, frame_ns=ns, deadline=self.proof.pending_since,
                           raw_present=raw is not None, target_present=target is not None,
                           raw_observed=None if raw is None else raw[1],
                           target_observed=None if target is None else target[1])
        return dict(failure=self.failure, bound=self.proof is not None, go=self.go,
                    static_targets=self.static_targets, verified_wires=self.verified_wires,
                    deferred_wires=self.deferred_wires, pending_wires=len(self.wires),
                    pending_wire_evidence=[dict(frame_ns=w['ns'], codes=w['codes'], observed=w['observed'],
                        deadline=w['deadline'], matching_candidates=self._candidates(w)) for w in self.wires],
                    max_wire_pending=self.max_wire_pending, max_wire_delay=self.max_wire_delay,
                    last_wire_match=self.last_wire_match,
                    last_target_clock=self.last_target_clock,
                    pending_receipt_evidence=pending,
                    live=None if self.proof is None else self.proof.report(),
                    scope='Independent exact-value candidate matching; no unique CAN sequence attribution')

    def close(self):
        if self.proof is not None:
            self.proof.close()

    def wire_verified(self, frame_ns, now):
        """Evidence for an exact frame, acquired no later than the query time."""
        return self.failure is None and any(r['frame_ns'] == frame_ns and
            r['verified_at'] <= now for r in self.wire_history)
