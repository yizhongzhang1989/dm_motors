"""Independent withdrawal observer proof with separate source and observer budgets; no ROS, motor or scheduling actions.

Pending evidence is never accepted. This component does not replace source,
driver, lifecycle, zero/FD, observer freshness or physical effort guards.
Bare CAN can match an exact validated tuple, not a unique target sequence.
"""
from collections import OrderedDict, deque
import ctypes as C
from functools import wraps
import json
import math
from pathlib import Path
import struct
import sys
import time

from withdrawal_receipt_verifier import Library, FIELDS, PROPOSAL, require


def terminal_errors(method):
    @wraps(method)
    def call(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        except Exception as error:
            self.failure = self.failure or str(error) or type(error).__name__
            raise ValueError(self.failure) from error
    return call


class WithdrawalObserverProof:
    RAW_LIMIT = TARGET_LIMIT = 256
    RECENT_LIMIT = 64
    SOURCE_AGE = .006
    RAW_RETENTION = .1

    def __init__(self, journal, expected, library, library_sha, go, *, evidence_seconds, read_clock=time.monotonic):
        require(evidence_seconds in (.008, .020), 'Explicit bound observer role required')
        self.evidence_seconds = evidence_seconds
        require(sys.byteorder == 'little', 'Unsupported receipt ABI')
        with Path(journal).open('rb') as f:
            line, padding = f.read(4096).split(b'\n', 1)
        require(not any(padding) and json.loads(line) ==
                dict(schema=1, capacity=5251, stride=200, **expected), 'Live journal binding')
        require(math.isfinite(go) and go >= 0, 'Invalid bound GO')
        self.api = Library(library, library_sha)
        self.lib = self.api.lib
        self.reader = self.lib.wp_reader(str(Path(journal)).encode())
        require(self.reader, self.api.error())
        self.kernel = self.lib.wp_create(expected['anchor'], expected['clearance'], expected['epoch'], go)
        if not self.kernel:
            self.lib.wp_reader_destroy(self.reader)
            self.reader = None
            raise ValueError(self.api.error())
        self.expected, self.go = dict(expected), go
        # Live callers use the local monotonic clock. Deterministic event tests
        # explicitly supply a simulated clock; that is not runtime evidence.
        self.read_clock = read_clock
        self.failure = None
        self.closed = False
        self.clock = 0.
        self.raws, self.targets = OrderedDict(), OrderedDict()
        self.recent = deque(maxlen=self.RECENT_LIMIT)
        self.last_raw_ns = self.last_target_sequence = self.count = self.limited = 0
        self.first_sequence = None
        self.pending_prefix = None
        self.pending_since = None
        self.maximum_join_age = self.maximum_after_preview = 0.
        self.max_raw_storage = self.max_target_storage = 0
        self.wire_checks = 0

    def _need(self, ok, reason):
        if not ok:
            self.failure = self.failure or reason
            raise ValueError(self.failure)

    def _clock(self, now):
        self._need(not self.closed and self.failure is None, self.failure or 'Proof closed')
        self._need(math.isfinite(now) and now >= self.clock, 'Proof callback clock regression')
        self.clock = now

    def close(self):
        if self.kernel:
            self.lib.wp_destroy(self.kernel)
            self.kernel = None
        if self.reader:
            self.lib.wp_reader_destroy(self.reader)
            self.reader = None
        self.closed = True

    @terminal_errors
    def raw(self, frame_ns, data, now, epoch):
        self._clock(now)
        self._need(epoch == self.expected['epoch'], 'Independent raw epoch changed')
        self._need(type(frame_ns) is int and frame_ns > self.last_raw_ns and
                   frame_ns * 1e-9 <= now, 'Independent raw chronology')
        data = bytes(data)
        self._need(len(data) == 8 and data[0] in (3, 0x13) and max(data[6:]) < 48,
                   'Independent raw identity/status/thermal boundary')
        self.raws[frame_ns] = (data, now)
        self.last_raw_ns = frame_ns
        while self.raws and next(iter(self.raws)) * 1e-9 < now - self.RAW_RETENTION:
            self.raws.popitem(last=False)
        self._need(len(self.raws) <= self.RAW_LIMIT, 'Raw proof storage exhausted')
        self.max_raw_storage = max(self.max_raw_storage, len(self.raws))

    @terminal_errors
    def target(self, row, now):
        self._clock(now)
        seq = row['sequence']
        self._need(type(seq) is int and seq == self.last_target_sequence + 1,
                   'Source target sequence gap/replay')
        self._need(row['source'] == self.expected['source'] and row['request_id'] == seq
                   and row['token'] == '' and row['valid_for'] == .05
                   and row['hold_until_lease_expiry'] is False and row['mode'] == 1,
                   'Live source target envelope')
        self._need(all(math.isfinite(row[k]) for k in ('position', 'velocity', 'kp', 'kd', 'torque')),
                   'Nonfinite observed target')
        self._need(all(math.isfinite(row[k]) for k in ('publication_lower', 'publication_upper'))
                   and row['publication_lower'] <= row['publication_upper'] <= now,
                   'Independent target publication clock')
        self.last_target_sequence = seq
        self.targets[seq] = (dict(row), now)
        # Prefix checking remains with the existing static proof. The first
        # dynamic target callback may precede poll(), even though its receipt
        # already exists. Keep the bounded recent prefix until poll binds its
        # sequence boundary. The unchanged first-receipt6ms deadline prevents
        # this eviction policy accepting a missed dynamic history later.
        if self.first_sequence is None:
            while len(self.targets) > self.TARGET_LIMIT:
                self.targets.popitem(last=False)
        elif self.first_sequence is not None:
            while self.targets and next(iter(self.targets)) < self.first_sequence:
                self.targets.popitem(last=False)
        self._need(len(self.targets) <= self.TARGET_LIMIT, 'Target proof storage exhausted')
        self.max_target_storage = max(self.max_target_storage, len(self.targets))

    def _read(self, slot):
        buf = (C.c_ubyte * 200)()
        status = self.lib.wp_read(self.reader, slot, buf)
        self._need(status >= 0, self.api.error())
        return status, (dict(zip(FIELDS, struct.unpack('<6Q8s18d', bytes(buf)))) if status else None)

    @terminal_errors
    def poll(self, now):
        self._clock(now)
        accepted = []
        # Four records bound work per call independently of the observer
        # deadline, preventing a corrupt journal from starving
        # the caller's independent STOP/heartbeat handling.
        for _ in range(4):
            self._need(self.count < 5251, 'Receipt capacity exhausted')
            status, r = self._read(self.count)
            # A producer may publish a new receipt after poll(now) began.
            # Compare it with the observation time after the acquire read.
            now = self.read_clock()
            self._clock(now)
            if status == 0:
                if self.pending_since is not None:
                    self._need(now < self.pending_since, 'Missing/uncommitted receipt deadline')
                elif self.first_sequence is None:
                    self._need(now < self.go + 15.506, 'First withdrawal receipt missing')
                elif self.targets:
                    first_target_time = next(iter(self.targets.values()))[0]['publication_lower']
                    self._need(now < first_target_time + self.evidence_seconds, 'Target lacks withdrawal receipt')
                break
            prefix = tuple(r[k] for k in FIELDS[1:21])
            self._need(self.pending_prefix is None or self.pending_prefix == prefix,
                       'Proposed receipt prefix changed')
            self.pending_prefix = prefix
            self._need(all(math.isfinite(r[k]) for k in FIELDS[7:21]), 'Nonfinite proposed receipt')
            self._need(r['revision'] == self.count and r['go'] == self.go and
                       r['epoch'] == self.expected['epoch'], 'Live receipt binding/revision')
            self._need(r['preview_at'] <= now, 'Future receipt preview')
            if self.first_sequence is None:
                self.first_sequence = r['sequence']
                while self.targets and next(iter(self.targets)) < self.first_sequence:
                    self.targets.popitem(last=False)
            self._need(r['sequence'] == self.first_sequence + self.count, 'Receipt target sequence changed')
            raw_time = r['frame_ns'] * 1e-9
            self._need(0 <= r['preview_at']-raw_time < self.SOURCE_AGE,
                       'Live preview guard freshness')
            # Fixed at source decision time, never at late callback/poll time.
            deadline = min(r['preview_at'] + self.evidence_seconds,
                           raw_time + self.SOURCE_AGE + self.evidence_seconds)
            self.pending_since = deadline
            self._need(now < deadline, 'Independent receipt observer deadline exceeded')
            raw = (C.c_ubyte * 8).from_buffer_copy(r['raw'])
            args = (self.kernel, r['index'], r['preview_at'], r['epoch'], r['frame_ns'], raw)
            output = (C.c_double * 17)()
            self._need(self.lib.wp_preview(*args, output) == 0, self.api.error())
            proposal = dict(zip(PROPOSAL, output))
            self._need(all(r[k] == proposal[k] for k in PROPOSAL if k in r),
                       'Live recomputed proposal mismatch')
            observed_raw = self.raws.get(r['frame_ns'])
            observed_target = self.targets.get(r['sequence'])
            if observed_raw is not None:
                self._need(observed_raw[0] == r['raw'], 'Receipt/raw observation mismatch')
            if observed_target is not None:
                t = observed_target[0]
                self._need(all(t[k] == r[k] for k in ('position', 'velocity', 'kp', 'kd'))
                           and t['torque'] == 0., 'Receipt/target observation mismatch')
            if status != 2 or observed_raw is None or observed_target is None:
                break  # Pending is not accepted; caller must keep polling.
            self._need(all(math.isfinite(r[k]) for k in FIELDS[21:]), 'Nonfinite committed receipt')
            self._need(r['preview_at'] <= r['final_at'] == r['publish_before'] <= r['publish_after'] <= now
                       and r['publish_before'] < self.go + 26.
                       and observed_target[1] >= r['publish_before'], 'Live publication chronology')
            age = r['final_at'] - r['frame_ns'] * 1e-9
            self._need(0 <= age < .006, 'Live final guard freshness')
            b = r['raw']
            q = ((b[1] << 8) | b[2]) * 25. / 65535. - 12.5
            w = ((b[3] << 4) | (b[4] >> 4)) * 100. / 4095. - 50.
            bound = self.lib.wp_bound(r['position'], r['velocity'], r['kp'], r['kd'], 0., q, w, age)
            self._need(bound == r['final_bound'] and bound <= .70, 'Live original final guard mismatch')
            t = observed_target[0]
            codes = (int((t['position']+12.5)/25*65535), int((t['velocity']+50)/100*4095),
                     int(t['kp']/500*4095), int(t['kd']/5*4095), 2047)
            self._need(codes == (int(proposal['position_code']), int(proposal['velocity_code']),
                                int(proposal['p_code']), 1638, 2047), 'Live driver codec mismatch')
            self._need(self.lib.wp_commit(*args) == 0, self.api.error())
            now = self.read_clock()
            self._clock(now)
            self._need(now < deadline,
                       'Independent receipt verification completed after observer deadline')
            item = dict(sequence=r['sequence'], index=r['index'], codes=codes,
                        publish_before=r['publish_before'], publish_after=r['publish_after'],
                        verified_at=now, raw_ns=r['frame_ns'], progress=r['progress'], alpha=r['alpha'])
            self.recent.append(item)
            accepted.append(item)
            self.count += 1
            self.limited += r['alpha'] < 1.
            self.maximum_join_age = max(self.maximum_join_age, now-r['frame_ns']*1e-9)
            self.maximum_after_preview = max(self.maximum_after_preview, now-r['preview_at'])
            del self.targets[r['sequence']]
            self.pending_prefix = self.pending_since = None
        return accepted

    @terminal_errors
    def wire(self, frame_ns, codes, now):
        """Return exact matching candidate sequences; never infer unique source.

        Only regular C MIT frames belong here. Original lifecycle proof must
        retain FC/FD/zero handling, owner/state matching and source-stop fences.
        No result establishes physical transmission unless the input was an
        independently observed actual TX frame.
        """
        self._clock(now)
        stamp = frame_ns * 1e-9
        self._need(type(frame_ns) is int and 0 <= now-stamp < .1 and
                   stamp < self.go + 26., 'Wire clock/endpoint boundary')
        candidates = tuple(r['sequence'] for r in self.recent if tuple(codes) == r['codes']
                           and r['publish_before'] <= stamp < r['publish_before']+.05)
        self._need(bool(candidates), 'Wire lacks an exact validated live target')
        self.wire_checks += 1
        return candidates

    @terminal_errors
    def finish(self, now):
        self.poll(now)
        self._need(self.pending_prefix is None and not self.targets, 'Unresolved terminal target/receipt')
        return self.report()

    def report(self):
        return dict(source_feedback_age_limit=self.SOURCE_AGE,
                    observer_seconds=self.evidence_seconds, observer_anchor='source_preview',
                    pending_deadline=self.pending_since,
                    failure=self.failure, receipts=self.count, limited=self.limited,
                    last_observed_clock=self.clock,
                    first_sequence=self.first_sequence, maximum_join_age=self.maximum_join_age,
                    maximum_after_preview=self.maximum_after_preview,
                    max_raw_storage=self.max_raw_storage, max_target_storage=self.max_target_storage,
                    pending=self.pending_prefix is not None, unmatched_targets=len(self.targets),
                    wire_checks=self.wire_checks,
                    scope='Incremental proof only; parent/monitor lifecycle and actual CAN provenance remain external')
