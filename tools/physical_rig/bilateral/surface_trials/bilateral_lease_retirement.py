"""Finite raw proof after intentionally ending an already-disabled AB session.

Call begin only after both independent off tails have completed. This object
never renews a heartbeat, sends a command, rearms a broker, or treats a cached
driver state/service reply as device disable evidence.
"""
import math


class LeaseRetirement:
    TIMEOUT = .250

    def __init__(self, epoch, identities):
        if type(epoch) is not int or not 0 < epoch < 2**64 or set(identities) != {1, 2, 3}:
            raise ValueError('Current uint64 epoch and all three identities required')
        self.epoch = epoch
        self.master_ids = {a: identities[a]['master_id'] for a in identities}
        self.started = self.finished = self.locked_at = None
        self.failure = None
        self.stops, self.disabled = {}, {}
        self.locked_status = None
        self.bound_fault_status = None

    def validate_begin(self, now, fault_status=None):
        if self.failure is not None or self.started is not None or type(now) not in (int, float) or not math.isfinite(now) or now <= 0:
            raise ValueError('One finite retirement fence required')
        if fault_status is not None:
            # A completed fault tail may already have an immutable broker latch.
            # Bind that exact cause; still demand new post-seal STOP/raw RX and
            # a post-seal status within the original 250ms. Never invent a new
            # healthy-to-fault transition or treat a changed cause as retirement.
            if (set(fault_status) != {'epoch','ready','endpoint_ready','error'} or
                    type(fault_status['epoch']) is not int or fault_status['epoch'] != self.epoch or
                    fault_status['ready'] is not False or fault_status['endpoint_ready'] is not False or
                    not isinstance(fault_status['error'],str) or
                    not fault_status['error'].startswith(('Emergency STOP latched:', 'FF guard latched:')) or
                    'STOP transmission failed' in fault_status['error']):
                raise ValueError('Exact existing hard-latch status required')
            return dict(fault_status)
        return None

    def begin(self, now, fault_status=None):
        bound = self.validate_begin(now, fault_status)
        self.bound_fault_status = bound
        self.started = now

    def begin_after_off_proof(self, now, off, fresh_disabled, fault_status=None):
        """Validate the latch before sealing; commit both local states together.

        No callbacks or I/O occur between validation and the assignments. A
        rejected attempt latches failure, so another loop cannot retry a seal.
        Known STOP transmission failures remain disqualifying. This transaction
        does not promise atomic delivery to the other independent process.
        """
        try:
            bound = self.validate_begin(now, fault_status)
            off.seal(now, fresh_disabled)
        except Exception as error:
            self.reject('Closing precondition: ' + repr(error))
            raise
        self.bound_fault_status = bound
        self.started = now

    def reject(self, reason):
        self.failure = self.failure or reason

    def tx(self, frame):
        if self.started is None or frame['received_steady'] * 1e-9 < self.started:
            return
        axis = frame['can_id']
        if axis not in self.master_ids:
            return
        if (frame['length'] != 8 or any(frame[k] for k in ('fd', 'error', 'extended', 'rtr'))
                or list(frame['data'][:8]) != [255]*7+[253]):
            self.reject('Non-STOP or malformed selected TX after retirement fence')
            return
        self.stops.setdefault(axis, frame['received_steady'])

    def rx(self, frame):
        if self.started is None or frame['received_steady'] * 1e-9 < self.started:
            return
        if frame['can_id'] not in self.master_ids.values():
            return
        if frame['length'] != 8 or any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')):
            self.reject('Malformed compact RX after retirement fence')
            return
        data = list(frame['data'][:8])
        axis, status = data[0] & 15, data[0] >> 4
        if (axis not in self.master_ids or frame['can_id'] != self.master_ids[axis]
                or (data[1] == 0 and data[2] in (0x33, 0x55, 0xaa))):
            return
        if status != 0:
            self.reject('Enabled/fault raw status after retirement fence')
            return
        previous = self.disabled.get(axis)
        if previous is not None and frame['received_steady'] <= previous['received_steady']:
            self.reject('Raw retirement RX duplicate/regression')
            return
        self.disabled[axis] = dict(received_steady=frame['received_steady'], data=data)

    def status(self, row, now):
        if self.started is None or now < self.started:
            return
        if type(row['epoch']) is not int or row['epoch'] != self.epoch:
            self.reject('Broker epoch changed during retirement')
            return
        if row['ready']:
            if self.locked_at is not None or self.bound_fault_status is not None:
                self.reject('Broker returned ready after retirement latch')
            return
        reason = row.get('error', '')
        expected = ('control owner heartbeat expired', 'independent monitor heartbeat expired')
        # endpoint_ready() includes broker ready_: it becomes false on a normal
        # latch too. Physical transport success is proved by post-STOP raw RX.
        expected_reason = (reason == self.bound_fault_status['error'] if self.bound_fault_status is not None
            else 'Emergency STOP latched:' in reason and any(v in reason for v in expected))
        if (row['endpoint_ready'] or not expected_reason or 'STOP transmission failed' in reason):
            self.reject('Unexpected broker fault instead of planned heartbeat retirement')
            return
        if self.locked_at is None:
            self.locked_at, self.locked_status = now, dict(row)

    def tick(self, now):
        if self.started is None:
            return False
        if not math.isfinite(now) or now < self.started:
            self.reject('Retirement clock invalid/regressed')
        if self.finished is None and self.failure is None:
            if now-self.started >= self.TIMEOUT:
                self.reject('Missing broker latch/ABC raw disable within 250ms')
            elif self.locked_at is not None and all(
                    a in self.stops and a in self.disabled
                    and self.disabled[a]['received_steady'] >= self.stops[a]
                    for a in self.master_ids):
                self.finished = now
        return self.finished is not None and self.failure is None

    def report(self):
        return dict(epoch=self.epoch, started=self.started, finished=self.finished,
                    timeout_s=self.TIMEOUT, locked_at=self.locked_at,
                    locked_status=self.locked_status, bound_fault_status=self.bound_fault_status, stops=dict(self.stops),
                    disabled=dict(self.disabled), failure=self.failure,
                    success=self.finished is not None and self.failure is None,
                    scope='Planned lease retirement after joint finite disabled proof; raw STOP/RX and broker latch only')
