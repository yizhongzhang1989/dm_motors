"""Bounded independent joins for one master-referenced C source.

Pending observations are not qualified. Each owner must call tick and stop on
failure; native force, geometry, lifecycle and withdrawal guards remain outside.
"""
import bisect
import copy
import csv
import hashlib
import json
import math
from collections import OrderedDict
from master_position_source_contract import SelectedTargetVerifier, KP, KD, codes

AGE = 8_000_000
CAPACITY = 64
META = {'schema', 'type', 'source', 'epoch', 'a_token', 'c_token', 'plan_sha', 'algorithm_sha'}
ENTRY = META | {'start', 'first_sequence', 'origin', 'rx', 'delivery', 'hex'}
DECISION = META | {'sequence', 'previous', 'stamp_ns', 'now', 'rx', 'delivery',
                   'hex', 'planned', 'elapsed', 'index', 'reference_a', 'error',
                   'correction', 'position'}


def integer(value, positive=True):
    if type(value) is not int or value < (1 if positive else 0):
        raise ValueError('Unsigned integral identity/time required')
    return value


def frame_bytes(frame, motor):
    if (frame['can_id'] != motor or frame['length'] != 8
            or len(frame['data']) != 8 or frame.get('channel', 0) != 0
            or any(frame.get(k, False) for k in ('fd', 'brs', 'error', 'extended', 'rtr'))):
        raise ValueError('Raw frame route/domain')
    integer(frame['received_steady'])
    return bytes(frame['data'])


def target_values(position):
    return dict(mode=1, position=position, velocity=0., kp=KP, kd=KD, torque=0.)


def stamp(row):
    return row['header']['stamp']['sec'] * 1_000_000_000 + row['header']['stamp']['nanosec']


def guarded(fn):
    def run(self, *args):
        if self.failure:
            return False
        try:
            fn(self, *args)
            return True
        except (ValueError, KeyError, TypeError, OverflowError, IndexError) as error:
            self.failure = f'{fn.__name__}: {error}'
            return False
    return run


class DynamicSourceProof:
    def __init__(self, binding, plan_path):
        self.binding = copy.deepcopy(binding)
        raw = plan_path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != binding['plan_sha']:
            raise ValueError('Pinned dynamic plan changed')
        integer(binding['epoch'])
        if binding['schema'] != 1 or not all(binding[k] for k in ('source', 'a_token', 'c_token')):
            raise ValueError('Dynamic identity missing')
        rows = list(csv.DictReader(raw.decode().splitlines()))
        self.times = [float(r['time']) for r in rows]
        self.positions = [float(r['position']) for r in rows]
        if (len(rows) != 13001 or self.times != [i / 500 for i in range(13001)]
                or any(float(r['axis']) != 3 or float(r['kp']) != KP or float(r['kd']) != KD
                       or float(r['velocity']) != 0. or float(r['torque']) != 0. for r in rows)):
            raise ValueError('Exact dynamic plan grid or fixed gains changed')
        self.failure = None
        self.entry = self.verifier = None
        self.raw_a = OrderedDict()
        self.raw_last = 0
        self.decisions = OrderedDict()
        self.targets = OrderedDict()
        self.completions = OrderedDict()
        self.wires = OrderedDict()
        self.last_received = self.last_verified = 0
        self.owner = None
        self.neutral_stamp = None
        self.last_dispatch = 0
        self.last_completion = 0
        self.counts = dict(raw_A=0, decisions=0, targets=0, completions=0, wires=0)
        self.maximum_pending = 0
        self.bound_start = None

    def _meta(self, row, fields):
        if set(row) != fields or row['type'] not in ('entry', 'decision'):
            raise ValueError('Exact witness schema required')
        for k in META - {'type'}:
            if row[k] != self.binding[k] or type(row[k]) is not type(self.binding[k]):
                raise ValueError('Witness binding changed: ' + k)

    def _sample(self, row):
        known = self.raw_a.get(row['rx'])
        if known is None:
            return False
        if known[0] != row['hex']:
            raise ValueError('Witness A frame conflicts with independent raw evidence')
        return True

    @guarded
    def raw(self, frame, now):
        data = frame_bytes(frame, 0)
        if data[0] & 15 != 1:
            raise ValueError('A RX topic delivered another motor')
        if data[0] == 1 and data[1] == 0 and data[2] in (0x33, 0x55, 0xaa):
            return
        rx = frame['received_steady']
        if rx > now or rx < self.raw_last:
            raise ValueError('Independent A raw chronology')
        old = self.raw_a.get(rx)
        if old is not None:
            if old[0] != data.hex():
                raise ValueError('Changed A bytes for same receive time')
            return
        self.raw_last = rx
        self.raw_a[rx] = (data.hex(), now)
        while len(self.raw_a) > 128:
            self.raw_a.popitem(last=False)
        self.counts['raw_A'] += 1
        self._advance(now)

    @guarded
    def witness(self, text, now):
        if type(text) is not str or len(text.encode()) > 2048:
            raise ValueError('Witness size/type')
        row = json.loads(text, parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Nonfinite JSON')))
        if row['type'] == 'entry':
            self._meta(row, ENTRY)
            if self.entry is not None:
                raise ValueError('Duplicate ENTRY')
            for k in ('start', 'first_sequence', 'rx', 'delivery'):
                integer(row[k])
            if (not 0 <= now - row['start'] < AGE or row['origin'] != self.positions[0]
                    or row['first_sequence'] < 3):
                raise ValueError('ENTRY origin/time/sequence')
            self.entry = dict(row, observed=now)
            self.last_received = self.last_verified = row['first_sequence'] - 1
            if self.bound_start is not None and abs(self.bound_start - row['start']) > 1:
                raise ValueError('ENTRY and parent GO clocks disagree')
        else:
            self._meta(row, DECISION)
            if self.entry is None:
                raise ValueError('DECISION without ENTRY')
            for k in ('sequence', 'previous', 'stamp_ns', 'now', 'rx', 'delivery'):
                integer(row[k])
            integer(row['index'], positive=False)
            if row['sequence'] != self.last_received + 1 or row['previous'] != self.last_received:
                raise ValueError('Missing/reordered/conflicting DECISION')
            if not 0 <= now - row['now'] < AGE:
                raise ValueError('Decision observation deadline')
            elapsed = row['elapsed']
            if not math.isfinite(elapsed) or not 0 <= elapsed < 26:
                raise ValueError('Decision elapsed time')
            index = bisect.bisect_right(self.times, elapsed) - 1
            if (index != row['index'] or self.positions[index] != row['planned']
                    or not 0 <= (row['now'] - self.entry['start']) * 1e-9 - elapsed < .006):
                raise ValueError('Decision differs from frozen plan/time')
            if self.neutral_stamp is not None and row['stamp_ns'] >= self.neutral_stamp:
                raise ValueError('New decision after NEUTRAL')
            self.last_received = row['sequence']
            self.decisions[row['sequence']] = dict(row, observed=now, expected=None, target_verified=False)
        self._advance(now)

    @guarded
    def target(self, row, now):
        sequence = integer(row['sequence'])
        if (row['client_id'] != self.binding['source'] or row['request_id'] != sequence
                or row['token'] or row['hold_until_lease_expiry'] or row['valid_for'] != .05):
            raise ValueError('Selected target source/envelope')
        t = row['target']
        if (type(t['mode']) is not int or t['mode'] != 1
                or any(not math.isfinite(t[k]) for k in ('position', 'velocity', 'kp', 'kd', 'torque'))
                or any(t[k] != v for k, v in target_values(t['position']).items())
                or any(t.get(k, 0.) != 0. for k in ('velocity_limit', 'current_ratio'))):
            raise ValueError('Selected target fixed fields')
        if self.neutral_stamp is not None and stamp(row) >= self.neutral_stamp:
            raise ValueError('New target after NEUTRAL')
        old = self.targets.get(sequence)
        if old is not None:
            if old['row'] != row:
                raise ValueError('Conflicting duplicate target')
            return
        self.targets[sequence] = dict(row=copy.deepcopy(row), observed=now, verified=False)
        self._advance(now)

    @guarded
    def completion(self, row, now):
        frame = row['frame']
        if frame['can_id'] != 3:
            return
        data = frame_bytes(frame, 3)
        if data == bytes.fromhex('7fff7ff0000007ff') or data[:7] == b'\xff' * 7:
            return  # Original zero and special-operation guards own these.
        c = row['context']
        if (row['epoch'] != self.binding['epoch'] or row['token'] != self.binding['c_token']
                or row['client_name'] != self.binding.get('prefix', '') + '/motor_3/motor_controller'
                or row['origin'] != 0 or not row['active'] or not c['present'] or c['held']
                or c['source_id'] != self.binding['source'] or c['session_id'] or c['motor_id'] != 3
                or not c['publisher_id'] or not c['absolute_position_valid']
                or (c['mapping_p'], c['mapping_v'], c['mapping_t']) != (12.5, 50., 10.)):
            raise ValueError('TX completion source/context identity')
        for k in ('dispatch_id', 'submitted_steady', 'selected_steady', 'send_started_steady', 'send_completed_steady'):
            integer(row[k])
        for k in ('lifecycle', 'source_sequence', 'source_stamp_ns', 'accepted_steady',
                  'valid_until_steady', 'prepared_steady', 'feedback_received_steady', 'feedback_count'):
            integer(c[k])
        if (not c['feedback_received_steady'] <= c['prepared_steady']
                or not c['accepted_steady'] <= c['prepared_steady'] <= row['submitted_steady']
                <= row['selected_steady'] <= row['send_started_steady']
                <= frame['received_steady'] <= row['send_completed_steady'] <= now
                or c['valid_until_steady'] < row['send_completed_steady']):
            raise ValueError('TX completion chronology/validity')
        identity = (c['publisher_id'], c['lifecycle'])
        if self.owner is not None and identity != self.owner:
            raise ValueError('TX producer lifecycle changed')
        self.owner = identity
        if row['dispatch_id'] <= self.last_dispatch or row['send_completed_steady'] < self.last_completion:
            raise ValueError('Selected C dispatch order')
        self.last_dispatch, self.last_completion = row['dispatch_id'], row['send_completed_steady']
        key = frame['received_steady']
        if key in self.completions:
            raise ValueError('Duplicate C frame completion')
        self.completions[key] = dict(row=copy.deepcopy(row), observed=now, verified=False)
        self._advance(now)

    @guarded
    def wire(self, frame, now):
        data = frame_bytes(frame, 3)
        key = frame['received_steady']
        if data == bytes.fromhex('7fff7ff0000007ff') or data[:7] == b'\xff' * 7:
            return
        old = self.wires.get(key)
        if old is not None and old['hex'] != data.hex():
            raise ValueError('Conflicting raw C transmission')
        if old is None:
            self.wires[key] = dict(hex=data.hex(), observed=now, verified=False)
        self._advance(now)

    @guarded
    def start(self, started_ns, now):
        integer(started_ns)
        if self.bound_start is not None:
            raise ValueError('Repeated GO binding')
        self.bound_start = started_ns
        if self.entry is not None and abs(self.entry['start'] - started_ns) > 1:
            raise ValueError('Parent GO and ENTRY disagree')
        self._advance(now)

    @guarded
    def withdraw(self, neutral_stamp, now):
        integer(neutral_stamp)
        if self.neutral_stamp is not None and self.neutral_stamp != neutral_stamp:
            raise ValueError('Conflicting NEUTRAL source stamp')
        self.neutral_stamp = neutral_stamp
        self._advance(now)

    @guarded
    def tick(self, now):
        self._advance(now)

    def _advance(self, now):
        if self.entry is not None and self.verifier is None:
            if self._sample(self.entry):
                self.verifier = SelectedTargetVerifier(self.entry)
            elif now - self.entry['start'] >= AGE:
                raise ValueError('ENTRY missing independent raw A')
        if self.verifier is not None:
            while self.last_verified + 1 in self.decisions:
                d = self.decisions[self.last_verified + 1]
                if not self._sample(d):
                    break
                expected = self.verifier.selected(dict(d, withdraw=0))
                if any(d[k] != v for k, v in expected.items() if k != 'codes'):
                    raise ValueError('Witness differs from independently selected target')
                d['expected'] = expected
                self.last_verified += 1
                self.counts['decisions'] += 1
        first = None if self.entry is None else self.entry['first_sequence']
        for seq, t in self.targets.items():
            if t['verified']:
                continue
            row = t['row']
            if first is None or seq < first:
                if row['target']['position'] == self.positions[0]:
                    t['verified'] = True  # Original static ARM/discovery target.
                    continue
                if first is not None:
                    raise ValueError('Nonstatic target before ENTRY first sequence')
            d = self.decisions.get(seq)
            if d and d['expected'] is not None:
                if (stamp(row) != d['stamp_ns'] or any(row['target'][k] != v
                        for k, v in target_values(d['expected']['position']).items())):
                    raise ValueError('Target does not equal its unique DECISION')
                d['target_verified'] = t['verified'] = True
                self.counts['targets'] += 1
            elif now - t['observed'] >= AGE:
                raise ValueError('Target missing exact DECISION')
        # ENTRY can arrive after a zero-correction first target on another topic.
        if first is not None:
            for seq, t in self.targets.items():
                if seq >= first and t['verified'] and not self.decisions.get(seq, {}).get('target_verified'):
                    t['verified'] = False
        for key, e in self.completions.items():
            if e['verified']:
                continue
            r, c = e['row'], e['row']['context']
            t = self.targets.get(c['source_sequence'])
            w = self.wires.get(key)
            if t and t['verified'] and w is not None:
                target = t['row']['target']
                if c['source_stamp_ns'] != stamp(t['row']):
                    raise ValueError('TX context source stamp mismatch')
                for a, b in [('position', 'position'), ('velocity', 'velocity'), ('kp', 'kp'), ('kd', 'kd'), ('feedforward', 'torque')]:
                    if c[a] != target[b]:
                        raise ValueError('TX context target changed')
                p, v, kp, kd, ff = codes(target['position'])
                selected = bytes([p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (kp >> 8),
                                  kp & 255, kd >> 4, ((kd & 15) << 4) | (ff >> 8), ff & 255]).hex()
                if bytes(r['frame']['data']).hex() != selected or w['hex'] != selected:
                    raise ValueError('Actual TX does not equal selected native bytes')
                e['verified'] = w['verified'] = True
                self.counts['completions'] += 1
                self.counts['wires'] += 1
            elif now - key >= AGE:
                raise ValueError('Actual TX missing target/context/raw join')
        for key, w in self.wires.items():
            if not w['verified'] and now - key >= AGE:
                raise ValueError('Raw C TX missing completion identity')
        for d in self.decisions.values():
            if d['expected'] is None and now - d['now'] >= AGE:
                raise ValueError('DECISION missing independent raw A')
            if not d['target_verified'] and now - d['now'] >= AGE and self.neutral_stamp is None:
                raise ValueError('DECISION missing selected target')
        if self.bound_start is not None and self.entry is None and now - self.bound_start >= AGE:
            raise ValueError('GO missing ENTRY')
        # Retain recent verified histories for repeated driver cycles; never
        # evict unresolved observations to make space for newer evidence.
        for values, verified in ((self.targets, 'verified'), (self.completions, 'verified'), (self.wires, 'verified')):
            while len(values) > CAPACITY:
                if not next(iter(values.values()))[verified]:
                    raise ValueError('Unresolved observation capacity')
                values.popitem(last=False)
        while len(self.decisions) > CAPACITY:
            oldest = next(iter(self.decisions.values()))
            if not oldest['target_verified']:
                raise ValueError('Unresolved decision capacity')
            self.decisions.popitem(last=False)
        self.maximum_pending = max(self.maximum_pending, len(self.decisions), len(self.targets), len(self.completions), len(self.wires))

    def report(self):
        return dict(failure=self.failure, counts=dict(self.counts), maximum_pending=self.maximum_pending,
                    entry_seen=self.entry is not None, start_bound=self.bound_start,
                    last_received=self.last_received, last_verified=self.last_verified,
                    neutral_seen=self.neutral_stamp is not None, hardware_admission=False)
