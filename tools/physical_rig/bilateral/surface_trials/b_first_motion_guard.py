"""Pure B first-motion decision primitive; never issues motor commands.

The coordinator must first prove the ENABLE-to-reply lineage, bind the current
bus epoch/source, and maintain independent STOP deadlines and off observation.
Receipt age is not device sample age. No differentiation of packet arrival gaps.
This module alone grants neither motion authority nor hardware admission.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class FirstMotionStop:
    reason: str
    received_ns: int
    observed_ns: int
    anchor_code: int
    position_code: int
    velocity_code: int
    delta_codes: int


class FirstMotionGuard:
    position_codes = 4
    velocity_twice_code_distance = 7
    maximum_receipt_age_ns = 20_000_000

    def __init__(self):
        self.anchor = None
        self.last_received_ns = None
        self.stop = None
        self.closed = False

    @staticmethod
    def _decode(can_id, data, received_ns, observed_ns):
        if can_id != 0 or len(data) != 8 or data[0] != 0x12:
            raise ValueError('Expected enabled B compact feedback, already lineage-checked')
        if (type(received_ns) is not int or type(observed_ns) is not int or
                received_ns <= 0 or observed_ns < received_ns or
                observed_ns - received_ns >= FirstMotionGuard.maximum_receipt_age_ns):
            raise ValueError('Stale or invalid host receipt chronology')
        packet = bytes(data)
        return (packet[1] << 8) | packet[2], (packet[3] << 4) | (packet[4] >> 4)

    def bind_enable_reply(self, can_id, data, received_ns, observed_ns):
        """Called once, after the enclosing protocol proves the FC reply."""
        if self.anchor is not None or self.closed:
            raise RuntimeError('First-motion guard cannot re-anchor or reopen')
        position, velocity = self._decode(can_id, data, received_ns, observed_ns)
        self.anchor = position
        return self._accept(position, velocity, received_ns, observed_ns)

    def observe(self, can_id, data, received_ns, observed_ns):
        if self.anchor is None or self.closed:
            raise RuntimeError('First-motion guard is not active')
        position, velocity = self._decode(can_id, data, received_ns, observed_ns)
        return self._accept(position, velocity, received_ns, observed_ns)

    def _accept(self, position, velocity, received_ns, observed_ns):
        if self.last_received_ns is not None and received_ns <= self.last_received_ns:
            raise ValueError('Duplicate or reordered feedback receipt')
        self.last_received_ns = received_ns
        if self.stop is not None:
            return self.stop
        delta = position - self.anchor
        position_trip = abs(delta) >= self.position_codes
        velocity_trip = abs(2 * velocity - 4095) >= self.velocity_twice_code_distance
        if position_trip or velocity_trip:
            self.stop = FirstMotionStop(
                'position_guard' if position_trip else 'velocity_guard',
                received_ns, observed_ns, self.anchor, position, velocity, delta)
        return self.stop

    def close(self):
        self.closed = True
