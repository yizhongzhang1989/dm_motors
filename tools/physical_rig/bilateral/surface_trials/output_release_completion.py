"""Bounded acquisition completion for a fixed release-performance endpoint.

This is an observation gate, never a motion/force qualification or an I/O loop.
Raw frames come from the already bound, independently supervised bus observer.
A additionally needs the source/lineage-validated output81 row from C26Proof.
B uses matched raw read/reply evidence; it has no typed output subscription.
Existing bus, identity, active-control, STOP and whole-window checks still apply.
"""
from collections import deque
import math
import struct

ALLOWANCE = .020
MAX_GAP = .020


class OutputReleaseCompletion:
    def __init__(self, started, bus_epoch, controller_source):
        if (not math.isfinite(started) or started <= 0
                or type(bus_epoch) is not int or bus_epoch <= 0
                or not isinstance(controller_source, str) or not controller_source):
            raise ValueError('Invalid output completion binding')
        self.started = started
        self.bus_epoch = bus_epoch
        self.source = controller_source
        self.queries = {a: deque(maxlen=64) for a in (1, 2)}
        self.replies = {a: deque(maxlen=64) for a in (1, 2)}
        self.endpoint = self.deadline = None
        self.completed = None
        self.failure = None

    def raw(self, direction, frame, now):
        if self.completed is not None or self.failure is not None:
            return
        data = list(frame['data'][:8])
        if len(data) != 8 or data[0] not in (1, 2):
            return
        axis = data[0]
        query = direction == 'TX' and frame['can_id'] == 0x7ff and data[1:] == [0, 0x33, 81, 0, 0, 0, 0]
        reply = direction == 'RX' and frame['can_id'] == 0 and data[1:4] == [0, 0x33, 81]
        if not (query or reply):
            return
        ns = frame['received_steady']
        if (type(ns) is not int or ns <= 0 or not math.isfinite(now)
                or ns * 1e-9 > now or frame['length'] != 8
                or any(frame[k] for k in ('fd', 'error', 'extended', 'rtr'))):
            self.failure = 'Malformed output81 boundary evidence'
            raise ValueError(self.failure)
        if ns * 1e-9 < self.started:
            return
        records = self.queries[axis] if query else self.replies[axis]
        value = None if query else struct.unpack('<f', bytes(data[4:]))[0]
        if value is not None and not math.isfinite(value):
            self.failure = 'Nonfinite output81 boundary value'
            raise ValueError(self.failure)
        if records and ns <= records[-1][0]:
            self.failure = 'Repeated/regressed output81 boundary record'
            raise ValueError(self.failure)
        records.append((ns, value))

    def _pairs(self, axis):
        # TX and RX callbacks may arrive in either order; join their original
        # acquisition timestamps only when polled after the ordinary bus pump.
        pairs = []
        previous_rx = 0
        for rx, value in self.replies[axis]:
            queries = [tx for tx, _ in self.queries[axis]
                       if previous_rx < tx < rx and rx - tx <= 20_000_000]
            if len(queries) == 1:
                pairs.append(dict(tx_ns=queries[0], rx_ns=rx, value=value))
            previous_rx = rx
        return pairs

    def poll(self, endpoint, hard_deadline, now, *, a_observation, bus_epoch,
             proof_failed=False):
        if self.failure is not None:
            raise ValueError(self.failure)
        try:
            if (not all(type(t) in (int, float) and math.isfinite(t)
                        for t in (endpoint, hard_deadline, now))
                    or not self.started < endpoint <= now + 5.1
                    or endpoint + ALLOWANCE > hard_deadline
                    or now > hard_deadline or bus_epoch != self.bus_epoch
                    or proof_failed):
                raise ValueError('Output completion clock/budget/epoch/proof rejected')
            deadline = endpoint + ALLOWANCE
            if self.endpoint is None:
                self.endpoint, self.deadline = endpoint, deadline
            elif endpoint != self.endpoint or deadline != self.deadline:
                raise ValueError('Output completion endpoint changed')
            if self.completed is not None:
                return self.completed
            if now < endpoint:
                return None
            if now > deadline:
                raise ValueError('Output81 release boundary acquisition expired')
            row = a_observation
            a_valid = bool(row is not None and row.get('motor_id') == 1
                           and row.get('source_id') == self.source
                           and row.get('bus_epoch') == self.bus_epoch
                           and row.get('state') == 1 and row.get('valid') is True
                           and row.get('register_address') == 81
                           and row.get('sensor') == 'output_encoder')
            brackets = {}
            for axis in (1, 2):
                pairs = self._pairs(axis)
                before = [r for r in pairs if r['rx_ns'] * 1e-9 <= endpoint]
                after = [r for r in pairs if endpoint <= r['rx_ns'] * 1e-9 <= now]
                if before and after:
                    lo, hi = before[-1], after[0]
                    if hi['rx_ns'] - lo['rx_ns'] <= 20_000_000:
                        brackets[axis] = dict(before=lo, after=hi)
                if axis == 1:
                    a_valid = a_valid and any(
                        r['rx_ns'] == row['rx_steady'] and r['value'] == row['output_position']
                        and r['rx_ns'] * 1e-9 >= endpoint for r in pairs)
            if a_valid and set(brackets) == {1, 2}:
                self.completed = dict(performance_end=endpoint,
                                      acquisition_deadline=deadline, observed_at=now,
                                      bus_epoch=self.bus_epoch, brackets=brackets,
                                      A_typed_rx_ns=row['rx_steady'],
                                      scope='Endpoint bracketing only; full5s coverage and dynamics assessed separately')
                return self.completed
            if now >= deadline:
                raise ValueError('Output81 release boundary missing at acquisition deadline')
            return None
        except (ValueError, KeyError, TypeError) as error:
            self.failure = str(error)
            raise ValueError(self.failure) from error

    def report(self):
        return dict(performance_end=self.endpoint, acquisition_deadline=self.deadline,
                    completed=self.completed, failure=self.failure)
