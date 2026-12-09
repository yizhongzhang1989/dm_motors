"""Offline candidate: original margin witness plus 100 ms inward progress.

This is not installed into any live supervisor. Two position bins over100ms
reject single-bin chatter without demanding a high minimum instantaneous speed.
Original20ms direction, interior4ms pair, geometry and time bounds all remain.
"""
from collections import deque
import copy

from contact_release_margin import MarginUnloadTrigger
from contact_release_margin import derive_witness as derive_margin_witness
from contact_release_trigger import POSITION_BIN


class PersistentUnloadTrigger(MarginUnloadTrigger):
    def __init__(self, go_time, face, *, enabled=True):
        super().__init__(go_time, face)
        self.persistence_enabled = enabled
        self.long_histories = {a: deque(maxlen=128) for a in (1, 2, 3)}
        self.persistence_proof = None

    def observe(self, observation):
        previous = self.last.get(observation.axis) if hasattr(observation, 'axis') else None
        candidate = super().observe(observation)  # Original validation first.
        h = self.long_histories[observation.axis]
        if previous and (observation.sequence != previous.sequence+1 or
                         observation.receive_time <= previous.receive_time or
                         observation.receive_time-previous.receive_time >= .020):
            h.clear()
        h.append(observation)
        for history in self.long_histories.values():
            while history and history[0].receive_time < self.now-.100:
                history.popleft()
        if candidate is None or not self.persistence_enabled or self.persistence_proof is not None:
            return candidate
        proof = {}
        for axis, history in self.long_histories.items():
            if (len(history) < 40 or self.now-history[0].receive_time < .095 or
                    self.now-history[-1].receive_time >= .005 or
                    any(not p.absolute_valid or not p.target_active for p in history)):
                self.event = None
                return None
            direction = self.sign if axis != 3 else -self.sign
            delta = history[-1].position-history[0].position
            if direction*delta < 2*POSITION_BIN-1e-8:
                self.event = None
                return None
            proof[str(axis)] = dict(first_sequence=history[0].sequence,
                last_sequence=history[-1].sequence, samples=len(history),
                first_receive_time=history[0].receive_time,
                last_receive_time=history[-1].receive_time, delta_mrad=delta*1000)
        self.persistence_proof = proof
        return candidate


def derive_witness(base):
    """Independent100ms packet proof in addition to the frozen margin binding.

    The parent's last packet sequence remains the end of each axis interval.
    Newer independent packets cannot change its endpoints. This factory is
    tested offline; integrating it requires new supervisor/source/raw audits.
    """
    MarginWitness, MarginBinding = derive_margin_witness(base)

    class PersistentWitness(MarginWitness):
        def __init__(self, go_time, face):
            super().__init__(go_time, face)
            self.detector = PersistentUnloadTrigger(go_time, face)

        def verify(self, event, now):
            proof = super().verify(event, now)
            if proof is None:
                return None
            stamp = event['host_time']
            persistence = {}
            for axis in (1, 2, 3):
                last = event['axes'][str(axis)]['last_feedback_count']
                rows = [p for p in self.histories[axis] if
                        stamp-.100 <= p.receive_time <= stamp and p.sequence <= last]
                if (len(rows) < 40 or rows[-1].sequence != last or
                        stamp-rows[0].receive_time < .095 or
                        stamp-rows[-1].receive_time >= .005):
                    raise ValueError('Independent persistence lacks100ms packet coverage')
                if any(not p.absolute_valid or not p.target_active or p.arrival_time > now for p in rows):
                    raise ValueError('Independent persistence has invalid/unavailable packet')
                if any(b.sequence != a.sequence+1 or not 0 < b.receive_time-a.receive_time < .020
                       for a, b in zip(rows, rows[1:])):
                    raise ValueError('Independent persistence has a packet gap')
                direction = self.detector.sign if axis != 3 else -self.detector.sign
                delta = rows[-1].position-rows[0].position
                if direction*delta < 2*POSITION_BIN-1e-8:
                    raise ValueError('Independent persistence lacks two inward position bins')
                persistence[str(axis)] = dict(first_sequence=rows[0].sequence,
                    last_sequence=rows[-1].sequence, samples=len(rows),
                    first_receive_time=rows[0].receive_time,
                    last_receive_time=rows[-1].receive_time, delta_mrad=delta*1000)
            proof['motion_persistence'] = copy.deepcopy(persistence)
            return proof

    class PersistentBinding(MarginBinding):
        def __init__(self, go_time, face):
            super().__init__(go_time, face)
            self.witness = PersistentWitness(go_time, face)

    return PersistentWitness, PersistentBinding
