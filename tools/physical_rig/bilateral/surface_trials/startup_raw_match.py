"""Bounded pre-enable counterpart of the frozen saved full-payload join.

Arrival order may differ between typed and raw subscriptions. Source order in
each lane must be strict. An exact raw timestamp settles a match immediately;
otherwise a later raw horizon must close the original +/-2 ns search window.
Original files remain untouched, including typed samples before raw coverage.
"""
from collections import Counter, deque
import math


AXES = (1, 2, 3)
PVT = ('native_position', 'velocity', 'torque', 'mos_temperature', 'rotor_temperature')
IDENTITY = ('motor_id', 'master_id', 'pmax', 'vmax', 'tmax', 'direction', 'software_offset')
MAX_PENDING = 8192
MAX_OBSERVATIONS = 65536
MAX_NEAR = 16


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class StartupRawMatch:
    def __init__(self):
        self.identity = {}
        self.raw = {a: deque() for a in AXES}
        self.typed = {a: deque() for a in AXES}
        self.raw_first = {}
        self.raw_last = {}
        self.raw_last_ns = {}
        self.raw_host = {}
        self.typed_last = {}
        self.matched_last = {}
        self.matched = Counter()
        self.before_raw = Counter()
        self.observed = Counter()
        self.failures = Counter()
        self.examples = {}
        self.maximum_pending = dict(raw=0, typed=0)
        self.total_observations = 0
        self.exhausted = False
        self.decision = None
        self.decision_at = None

    def fault(self, reason, detail=None):
        self.failures[reason] += 1
        if detail is not None and len(self.examples.setdefault(reason, [])) < 3:
            self.examples[reason].append(detail)

    def observe(self, kind, row):
        if self.decision is not None or self.exhausted:
            return
        if kind not in ('state', 'feedback', 'wire'):
            return
        if kind == 'wire' and row.get('kind') != 'RX':
            return
        self.total_observations += 1
        if self.total_observations > MAX_OBSERVATIONS:
            self.fault('raw_join_observation_budget')
            self.exhausted = True
            return
        try:
            axis = self._raw(row) if kind == 'wire' else self._state(row) if kind == 'state' else self._typed(row)
            if axis is not None:
                self._drain(axis)
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            self.fault('raw_join_malformed_' + kind, str(error))

    def _state(self, row):
        axis = row['axis']
        if type(axis) is not int or axis not in AXES:
            raise ValueError('state axis')
        ident = {key: row[key] for key in IDENTITY}
        if (ident['motor_id'] != axis or type(ident['master_id']) is not int or
                not 0 <= ident['master_id'] <= 0x7ff or
                (ident['pmax'], ident['vmax'], ident['tmax']) != (12.5, 50., 10.) or
                ident['direction'] not in (-1., 1.) or not finite(ident['software_offset'])):
            raise ValueError('unsupported physical codec identity')
        if axis in self.identity and self.identity[axis] != ident:
            self.fault('raw_join_identity_changed', axis)
            return None
        self.identity[axis] = ident
        return axis

    def _typed(self, row):
        axis, stamp, count = row['axis'], row['receive_time'], row['feedback_count']
        if (type(axis) is not int or axis not in AXES or not finite(stamp) or stamp <= 0 or
                type(count) is not int or count <= 0 or not finite(row['host_time']) or
                row['host_time'] < stamp or not all(finite(row[k]) for k in PVT + ('position', 'absolute_position'))):
            raise ValueError('typed feedback fields')
        if axis in self.typed_last:
            old_t, old_count = self.typed_last[axis]
            if stamp <= old_t or count != old_count + 1:
                self.fault('raw_join_typed_order_or_counter', (axis, stamp, count))
                return None
        self.typed_last[axis] = (stamp, count)
        self.observed['typed_' + str(axis)] += 1
        if len(self.typed[axis]) >= MAX_PENDING:
            self.fault('raw_join_pending_typed_budget', axis)
            self.exhausted = True
            return None
        self.typed[axis].append({k: row[k] for k in
            ('motor_id', 'receive_time', 'feedback_count', 'position', 'absolute_position', 'absolute_position_valid') + PVT})
        self.maximum_pending['typed'] = max(self.maximum_pending['typed'], len(self.typed[axis]))
        return axis

    def _raw(self, row):
        ns, host = row['received_steady'], row['host_ns']
        if type(ns) is not int or ns <= 0 or type(host) is not int or host < ns:
            raise ValueError('raw acquisition/receipt clock')
        data = bytes.fromhex(row['data_hex'])
        if len(data) != row['length'] or row['length'] != 8 or any(
                row[k] is not False for k in ('fd', 'extended', 'rtr', 'error')):
            raise ValueError('raw classic CAN format')
        axis = data[0] & 15
        register = data[0] in AXES and data[1] == 0 and data[2] in (0x33, 0x55, 0xaa)
        if register or axis not in AXES:
            return None
        # Bound rig uses master0. Check actual identities before any match.
        if row['can_id'] != 0:
            return None
        stamp = ns * 1e-9
        if axis in self.raw_last and (ns <= self.raw_last_ns[axis] or stamp <= self.raw_last[axis]):
            self.fault('raw_join_raw_source_order', (axis, ns))
            return None
        self.raw_first.setdefault(axis, stamp)
        self.raw_last[axis], self.raw_last_ns[axis], self.raw_host[axis] = stamp, ns, host * 1e-9
        self.observed['raw_' + str(axis)] += 1
        if len(self.raw[axis]) >= MAX_PENDING:
            self.fault('raw_join_pending_raw_budget', axis)
            self.exhausted = True
            return None
        p, v, t = data[1] * 256 + data[2], data[3] * 16 + (data[4] >> 4), (data[4] & 15) * 256 + data[5]
        self.raw[axis].append(dict(time=stamp, payload=(p * 25. / 65535. - 12.5,
            v * 100. / 4095. - 50., t * 20. / 4095. - 10., data[6], data[7]),
            used=False, status=data[0] >> 4, master=row['can_id']))
        self.maximum_pending['raw'] = max(self.maximum_pending['raw'], len(self.raw[axis]))
        return axis

    def _drain(self, axis):
        if axis not in self.identity or axis not in self.raw_last:
            return
        ident = self.identity[axis]
        if ident['master_id'] != 0:
            self.fault('raw_join_unsupported_master', axis)
            self.exhausted = True
            return
        raw, typed = self.raw[axis], self.typed[axis]
        while typed:
            row = typed[0]
            stamp = row['receive_time']
            while raw and raw[0]['time'] < stamp - 2e-9:
                raw.popleft()
            near = []
            for frame in raw:
                if frame['time'] > stamp + 2e-9:
                    break
                near.append(frame)
                if len(near) > MAX_NEAR:
                    self.fault('raw_join_timestamp_density', axis)
                    self.exhausted = True
                    return
            exact = [f for f in near if f['time'] == stamp]
            if not exact and self.raw_last[axis] <= stamp + 2e-9:
                return  # A later raw callback can still resolve this sample.
            typed.popleft()
            if (row['motor_id'] != axis or row['absolute_position_valid'] is not True or
                    row['position'] != ident['direction'] * row['absolute_position'] + ident['software_offset']):
                self.fault('raw_join_typed_identity_coordinate', (axis, row['feedback_count']))
            def same(frame):
                values = frame['payload']
                decoded = (values[0], ident['direction'] * values[1], ident['direction'] * values[2], *values[3:])
                return all(abs(row[key] - value) <= 1e-12 for key, value in zip(PVT, decoded))
            candidates = [f for f in (exact if exact else near) if same(f)]
            if len(candidates) == 1:
                frame = candidates[0]
                if frame['used']:
                    self.fault('raw_join_raw_reused', (axis, row['feedback_count']))
                frame['used'] = True
                if frame['status'] not in (0, 1):
                    self.fault('raw_join_motor_fault_status', (axis, frame['status']))
                self.matched[axis] += 1
                self.matched_last[axis] = (stamp, row['feedback_count'])
            elif self.raw_first[axis] <= stamp <= self.raw_last[axis]:
                self.fault('raw_join_full_payload_missing_or_ambiguous', (axis, stamp, row['feedback_count'], len(candidates)))
            elif stamp < self.raw_first[axis]:
                self.before_raw[axis] += 1
            else:
                raise ValueError('unresolved raw horizon consumed')

    def issues(self):
        return ['Raw recording payload qualification: ' + key + '=' + str(value)
                for key, value in sorted(self.failures.items())]

    def ready(self, feedback, requested, now):
        if self.decision is not None or self.failures or not finite(now) or not finite(requested):
            return False
        for axis in AXES:
            row = feedback.get(str(axis))
            if (row is None or self.typed[axis] or axis not in self.raw_last or
                    self.matched_last.get(axis) != (row['receive_time'], row['feedback_count']) or
                    self.typed_last.get(axis) != self.matched_last[axis] or
                    not requested <= row['receive_time'] <= now or
                    not 0 <= now - self.raw_last[axis] < .020 or
                    not 0 <= now - self.raw_host[axis] < .020):
                return False
        return True

    def seal(self, decision, now):
        if self.decision is not None or decision not in ('qualified', 'rejected') or not finite(now):
            raise ValueError('Invalid or repeated raw qualification seal')
        self.decision, self.decision_at = decision, now

    def snapshot(self):
        return dict(decision=self.decision, decision_at=self.decision_at,
            identity=self.identity, failures=dict(self.failures), examples=self.examples,
            total_observations=self.total_observations, maximum_pending=self.maximum_pending,
            limits=dict(pending_per_axis_per_stream=MAX_PENDING, observations=MAX_OBSERVATIONS, near_candidates=MAX_NEAR),
            observed=dict(self.observed), matched=dict(self.matched), before_raw_coverage=dict(self.before_raw),
            raw_first=self.raw_first, raw_last=self.raw_last, typed_last=self.typed_last,
            matched_last=self.matched_last, pending={str(a): dict(raw=len(self.raw[a]), typed=len(self.typed[a])) for a in AXES},
            scope='Pre-enable original full-payload overlap join only. Original files and typed samples outside initial raw coverage retained. No enabled-capture qualification.')


def poll_with_raw(arm, evidence, extra_issues, raw, now):
    """Retain one request and the original deadlines; wait for unresolved raw."""
    if arm.requested is None or arm.ack is not None or arm.rejection is not None:
        return None
    issues = list(extra_issues) + raw.issues()
    if (evidence.quality() or issues or not finite(now) or
            not 0 <= now - arm.requested < .2):
        return arm.poll(evidence, issues, now)  # Original explicit rejection path.
    if not raw.ready(arm.feedback, arm.requested, now):
        return None
    ack = arm.poll(evidence, issues, now)
    if ack is not None:
        raw.seal('qualified', now)
    return ack
