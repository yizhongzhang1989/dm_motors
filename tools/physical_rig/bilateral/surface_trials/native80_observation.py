"""Independent RID80 recording/correlation. Host timing never implies device age.

This module issues no motor requests and changes no control target or anchor.
MotorPositionObservation has no RID field: the declared RID80 is checked against
independently acquired raw CAN TX/RX before a point becomes eligible.
"""
import bisect
import math
import struct

WINDOW_NS = 20_000_000
TOPIC = '/motor_2/position_observation'
FILENAME = 'native80.jsonl'
SCHEMA = 'motor_native80_v1'


def require(ok, message):
    if not ok:
        raise ValueError('B native80: ' + message)


def frame_record(message):
    return dict(id=message.can_id, length=message.length, channel=message.channel,
                fd=message.fd, brs=message.brs, extended=message.extended,
                rtr=message.rtr, error=message.error, data=bytes(message.data).hex(),
                ns=message.received_steady)


def record(item, observed_at):
    require('native_position' in item and 'output_position' not in item,
            'requires MotorPositionObservation, not output81')
    require(item.get('register_address', 80) == 80 and
            item.get('sensor', 'motor_encoder') == 'motor_encoder' and
            item.get('schema', SCHEMA) == SCHEMA, 'wrong sensor/schema')
    require(math.isfinite(observed_at) and observed_at > 0, 'invalid receive time')
    return dict(item, schema=SCHEMA, sensor='motor_encoder', register_address=80,
                observed_at=observed_at, raw_correlated=False)


class Native80Guard:
    def __init__(self, source, epoch, task_id=0, mapping=(12.5, 50.0, 10.0),
                 direction=1.0, software_offset=0.0):
        require(bool(source) and epoch > 0, 'source and bus epoch required')
        self.source, self.epoch, self.task_id = source, epoch, task_id
        self.mapping, self.direction, self.software_offset = tuple(mapping), direction, software_offset
        self.rows, self.pending, self.pairs = [], [], []
        self.wire = {'tx': {}, 'rx': {}}
        self.times = {'tx': [], 'rx': []}
        self.latest = None
        self.identity = None
        self.last_id = self.last_rx = self.last_completed = 0
        self.retired_ns = None
        self.claimed_starts, self.claimed_ends = [], []

    def accept_wire(self, kind, item, observed_at_ns):
        require(kind in self.wire, 'unknown wire direction')
        data = bytes.fromhex(item['data'])
        if len(data) != 8 or data[:3] != bytes([2, 0, 0x33]):
            return False
        require(item['id'] == (0x7ff if kind == 'tx' else 0), 'wrong raw route')
        require(item['length'] == 8 and not any(item[k] for k in
                ['channel', 'fd', 'brs', 'extended', 'rtr', 'error']), 'raw envelope')
        ns = item['ns']
        require(type(ns) is int and 0 < ns <= observed_at_ns, 'future/unknown raw acquisition')
        saved = dict(item)
        prior = self.wire[kind].get(ns)
        if prior is not None:
            require(prior == saved, 'conflicting raw frame at identical timestamp')
            return False  # An identical delivered witness never counts as another transaction.
        require(sum(len(v) for v in self.wire.values()) < 18000, 'bounded raw storage')
        if data[3] == 80 and kind == 'tx':
            i = bisect.bisect_right(self.claimed_starts, ns) - 1
            if i >= 0:
                require(not self.claimed_starts[i] < ns <= self.claimed_ends[i],
                        'additional TX inside already correlated transaction')
        self.wire[kind][ns] = saved
        bisect.insort(self.times[kind], ns)
        self._reconcile(observed_at_ns)
        return True

    def accept(self, item, at):
        row = record(item, at)
        require(row['source_id'] == self.source and row['motor_id'] == 2 and
                row['bus_epoch'] == self.epoch and row['task_id'] == self.task_id,
                'source/motor/task/bus identity')
        require(row['device_sample_time_known'] is False, 'unexpected device age claim')
        require(len(self.rows) < 8000, 'bounded observation storage')
        self.rows.append(row)
        if not row['valid'] or row['state'] != 1:
            require(not row['valid'], 'valid flag on non-complete state')
            return False  # Retain timeout/cancellation, never refresh eligibility.
        require(not row['session_locked'] and math.isfinite(row['native_position']),
                'locked/nonfinite point')
        require(row['direction'] in (-1, 1) and math.isfinite(row['software_offset']) and
                all(math.isfinite(row[k]) and row[k] > 0 for k in
                    ['mapping_p', 'mapping_v', 'mapping_t']) and
                tuple(row[k] for k in ['mapping_p', 'mapping_v', 'mapping_t']) == self.mapping and
                row['direction'] == self.direction and row['software_offset'] == self.software_offset,
                'mapping metadata')
        req, tx, rx, done = (row[k] for k in
                            ['requested_steady', 'tx_steady', 'rx_steady', 'completed_steady'])
        now = round(at * 1e9)
        require(all(type(v) is int for v in [req, tx, rx, done]) and
                0 < req <= tx < rx <= done <= now and done - req < WINDOW_NS,
                'transaction timing/deadline')
        require(0 <= now - rx < WINDOW_NS, 'late observation delivery')
        identity = (row['source_id'], row['task_id'], row['observation_epoch'], row['bus_epoch'])
        require(row['observation_epoch'] > 0 and
                (self.identity is None or self.identity == identity), 'source context changed')
        require(row['observation_id'] > self.last_id and rx > self.last_rx and
                row['completed_count'] > self.last_completed, 'duplicate/regressing observation')
        self.identity = identity
        self.last_id, self.last_rx, self.last_completed = row['observation_id'], rx, row['completed_count']
        self.pending.append(row)
        self._reconcile(now)
        return row['raw_correlated']

    def _reconcile(self, now_ns):
        while self.pending:
            row = self.pending[0]
            tx, rx = row['tx_steady'], row['rx_steady']
            t, r = self.wire['tx'].get(tx), self.wire['rx'].get(rx)
            if t is None or r is None:
                require(now_ns - row['requested_steady'] < WINDOW_NS,
                        'missing independent raw witness at20ms')
                return
            require(not self.claimed_ends or tx > self.claimed_ends[-1],
                    'overlapping/reused raw transaction')
            td, rd = bytes.fromhex(t['data']), bytes.fromhex(r['data'])
            require(td == bytes([2, 0, 51, 80, 0, 0, 0, 0]) and
                    rd[:4] == bytes([2, 0, 51, 80]), 'raw sensor/request mismatch')
            for kind in ['tx', 'rx']:
                lo = bisect.bisect_right(self.times[kind], tx)
                hi = bisect.bisect_right(self.times[kind], rx)
                native = [ns for ns in self.times[kind][lo:hi]
                          if bytes.fromhex(self.wire[kind][ns]['data'])[3] == 80]
                require(native == ([] if kind == 'tx' else [rx]), 'ambiguous raw transaction')
            raw, value = struct.unpack('<I', rd[4:])[0], struct.unpack('<f', rd[4:])[0]
            require(raw == row['raw_value'] and value == row['native_position'], 'raw value mismatch')
            row['raw_correlated'] = True
            row['eligible_before_retirement'] = self.retired_ns is None
            self.pairs.append(dict(observation_id=row['observation_id'], source_id=self.source,
                                   observation_epoch=row['observation_epoch'], bus_epoch=self.epoch,
                                   register_address=80, tx_ns=tx, rx_ns=rx, raw_value=raw))
            self.claimed_starts.append(tx)
            self.claimed_ends.append(rx)
            if self.retired_ns is None:
                self.latest = row
            self.pending.pop(0)

    def check(self, now, first_target):
        require(self.retired_ns is None, 'retired source cannot become current')
        self._reconcile(round(now * 1e9))
        if self.latest is None:
            require(now - first_target < .040, 'initial correlated coverage absent')
            return False
        require(self.rows[-1]['state'] == 1 and self.rows[-1]['valid'], 'invalid transaction while active')
        require(0 <= now - self.latest['rx_steady'] * 1e-9 < .020, 'observation stale')
        return True

    def retire(self, at):
        if self.retired_ns is None:
            self.retired_ns = round(at * 1e9)
        self.latest = None

    def finish(self, now):
        self._reconcile(round(now * 1e9))
        require(not self.pending, 'uncorrelated records at close')
        if self.pairs:
            for kind, field in [('tx', 'tx_ns'), ('rx', 'rx_ns')]:
                actual = {ns for ns, frame in self.wire[kind].items()
                          if self.pairs[0]['tx_ns'] <= ns <= self.pairs[-1]['rx_ns']
                          and bytes.fromhex(frame['data'])[3] == 80}
                require(actual == {pair[field] for pair in self.pairs},
                        'unassigned raw RID80 transaction inside recorded interval')
        return dict(schema=SCHEMA, register_address=80, valid_correlated=len(self.pairs),
                    records=len(self.rows), device_sample_time_known=False,
                    retired_ns=self.retired_ns, pairs=list(self.pairs))
