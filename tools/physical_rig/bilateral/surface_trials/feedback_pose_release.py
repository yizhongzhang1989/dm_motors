"""Independent raw arrival and advance endpoint binding for C-only preparation.

Each observer retains its own original compact frames. A source notice names a
future endpoint but cannot prove arrival, withdrawal, or disabled hardware.
"""
from collections import deque
import copy
import math

BIN = 25/65535
PROTOCOL = FACE = 'feedback_pose_prepare7_v1'
LIMIT = 7.
AUDITED_WINDOWS = ()


def finite(v):
    return type(v) in (float, int) and math.isfinite(v)


def require(value, message):
    if not value:
        raise ValueError(message)


class RawArrival:
    def __init__(self, origins):
        require(set(origins) == {1, 3} and all(finite(v) for v in origins.values()),
                'Original measured A/C references required')
        self.origins = dict(origins)
        self.rows = {a: deque(maxlen=1024) for a in origins}
        self.counts = {a: 0 for a in origins}

    def observe(self, frame, observed):
        data = bytes(frame['data'])
        if frame['can_id'] != 0 or len(data) != 8 or data[0] & 15 not in self.rows:
            return
        if data[1] == 0 and data[2] in (0x33, 0x55, 0xaa):
            return
        require(frame['length'] == 8 and not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')),
                'Malformed pose compact frame')
        a = data[0] & 15
        ns = frame['received_steady']
        require(type(ns) is int and ns > 0 and finite(observed) and 0 <= observed-ns*1e-9 < .020,
                'Stale/future independent pose raw frame')
        queue = self.rows[a]
        require(not queue or ns > queue[-1]['ns'], 'Reordered pose compact acquisition')
        require(data[0] >> 4 in ((0,) if a == 1 else (0, 1)) and max(data[6:]) < 48,
                'Pose A enabled, C fault, or hot compact frame')
        row = dict(ns=ns, code=int.from_bytes(data[1:3], 'big'), status=data[0] >> 4,
                   observed=observed, data_hex=data.hex())
        queue.append(row)
        self.counts[a] += 1
        while len(queue) > 2 and queue[1]['ns']*1e-9 < ns*1e-9-.65:
            queue.popleft()

    def verify(self, start, go, now):
        require(all(finite(v) for v in (start, go, now)) and go+.5 <= start < go+6.
                and start <= now <= start+.020, 'Unbound or late arrival notice')
        result = {}
        begin = start-.5
        for a in (1, 3):
            rows = [r for r in self.rows[a] if r['ns']*1e-9 <= start]
            require(rows and rows[0]['ns']*1e-9 <= begin, 'Missing full half-second arrival history')
            first = max(i for i, r in enumerate(rows) if r['ns']*1e-9 <= begin)
            window = rows[first:]
            require(0 <= start-window[-1]['ns']*1e-9 < .006,
                    'Arrival last raw sample exceeds source freshness')
            require(all(0 < (r['ns']-l['ns'])*1e-9 < .006 for l, r in zip(window, window[1:])),
                    'Arrival interior raw gap')
            require(all(r['status'] == (0 if a == 1 else 1) for r in window), 'Arrival lifecycle differs')
            codes = [r['code'] for r in window]
            require(max(codes)-min(codes) <= 2 and
                    all(abs(c*BIN-12.5-self.origins[a]) <= 2*BIN+1e-12 for c in codes),
                    'Arrival differs from original pose or is unsettled')
            result[str(a)] = dict(original_native=self.origins[a], first=copy.deepcopy(window[0]),
                last=copy.deepcopy(window[-1]), samples=len(window), minimum_code=min(codes), maximum_code=max(codes),
                maximum_gap_s=max((r['ns']-l['ns'])*1e-9 for l, r in zip(window, window[1:])))
        return dict(passed=True, go=go, unload_start=start, verified_at=now, axes=result)


class ReleaseBinding:
    def __init__(self, go_time, face=FACE, *, direction_c, windows=AUDITED_WINDOWS, evidence_deadline=.004):
        require(face == FACE and direction_c == -1 and windows == AUDITED_WINDOWS,
                'Exact feedback pose protocol required')
        require(finite(go_time) and go_time > 0 and evidence_deadline in (.004, .008, .020),
                'Bound source start and observer deadline required')
        self.go_time = self.last_clock = go_time
        self.evidence_deadline = evidence_deadline
        self.proposal = self.proposal_arrival = self.verified = None
        self.first_transition = self.failure = None
        self.fallback = False
        self.witness = None  # This protocol verifies raw frames, never a motion-trigger surrogate.

    @property
    def event_time(self):
        return None if self.proposal is None else self.proposal['endpoint']

    @property
    def plan_end(self):
        return self.go_time+LIMIT if self.event_time is None else self.event_time

    def fail(self, message):
        self.failure = self.failure or message
        raise ValueError(self.failure)

    def accept(self, event, now, *, history, source, epoch):
        require(self.proposal is None and self.failure is None, 'Repeated or failed pose endpoint binding')
        require(event.get('type') == 'POSE_UNLOAD' and event['started'] == self.go_time
                and event['source'] == source and event['epoch'] == epoch
                and type(event['revision']) is int and event['revision'] > 0,
                'Pose event source, start, epoch or revision differs')
        require(event['original_a'] == history.origins[1] and event['original_c'] == history.origins[3],
                'Pose event shifted original reference')
        start = event['unload_start']
        require(finite(start) and event['endpoint'] == start+1. and finite(event['reference'])
                and abs(event['reference']-history.origins[3]) <= .05+BIN,
                'Pose event unload duration or reference differs')
        arrival = history.verify(start, self.go_time, now)
        self.proposal = copy.deepcopy(event)
        self.proposal_arrival = now
        self.verified = dict(protocol=PROTOCOL, event=copy.deepcopy(event), arrival=arrival,
                             verified_at=now, motion_witness=False, physical_zero_proved=False)
        return self.verified

    def propose(self, event, now):
        self.fail('Pose event requires independent original raw arrival verification')

    def tick(self, now):
        if self.failure:
            raise ValueError(self.failure)
        if not finite(now) or now < self.last_clock:
            self.fail('Invalid pose observer clock')
        self.last_clock = now
        if self.proposal is None and now >= self.go_time+6.:
            self.fail('Pose arrival absent before six-second deadline')
        if now > self.plan_end+self.evidence_deadline and self.first_transition is None:
            self.fail('Pose source transition missing by original observer deadline')
        return self.verified

    def transition(self, now):
        self.tick(now)
        if self.first_transition is None:
            if self.event_time is None or not self.event_time <= now <= self.event_time+self.evidence_deadline:
                self.fail('Source transition outside independently bound pose endpoint')
            self.first_transition = now

    def report(self):
        return copy.deepcopy(dict(protocol=PROTOCOL, proposal=self.proposal, proposal_arrival=self.proposal_arrival,
            verified=self.verified, event_time=self.event_time, first_transition=self.first_transition,
            fallback=False, failure=self.failure, evidence_deadline=self.evidence_deadline,
            raw_zero_deadline=.004, maximum_active_seconds=LIMIT))


# Compatibility name imported by the retained proof; this protocol does not
# construct moving-input observations or award moving-release credit.
Observation = None


class TargetLifecycle:
    """Independent live gain/order check; exact proposal timing is replayed offline."""
    def __init__(self):
        self.sequence = 0
        self.last_codes = (82, 2457)
        self.unloading = False
        self.checked = 0

    @staticmethod
    def gains(elapsed):
        u = min(1., max(0., elapsed))
        fraction = 1-u*u*u*(10+u*(-15+6*u))
        return tuple(math.floor(code*fraction+.5) for code in (82, 2457))

    def observe(self, row, binding):
        from source_clock_interval import publication_interval
        require(type(row['sequence']) is int and row['sequence'] > self.sequence,
                'Pose target sequence reordered')
        t = row['target']
        codes = (int(t['kp']*4095/500), int(t['kd']*4095/5))
        if row['sequence'] == 1 and binding is None:
            # Retain the original disabled discovery probe's cold-DDS rule.
            # It cannot establish enabled operation; CHECK and ARM are separate.
            require(codes == (82, 2457), 'Disabled pose discovery gains changed')
            self.sequence = 1
            self.checked += 1
            return
        interval = publication_interval(row)
        event = None if binding is None else binding.proposal
        if event is None:
            require(codes == (82, 2457), 'Pose gain reduction before independent arrival')
        else:
            # The source proposes before stamping/publishing. Its retained
            # publish-gap guard bounds this interval by8ms; exact model time,
            # reference and every gain code still require compiled replay.
            start = event['unload_start']
            high = self.gains(interval['lower']-.008-start)
            low = self.gains(interval['upper']-start)
            require(all(lo <= actual <= hi for lo, actual, hi in zip(low, codes, high)),
                    'Pose gain code differs from independently bound unload time')
            if interval['lower'] >= start:
                require(abs(t['position']-event['reference']) < 1e-10,
                        'Pose reference moved during unloading')
        if codes != (82, 2457):
            self.unloading = True
        if self.unloading:
            require(all(a <= b for a, b in zip(codes, self.last_codes)), 'Pose gains increased after unloading')
        self.last_codes = codes
        self.sequence = row['sequence']
        self.checked += 1
