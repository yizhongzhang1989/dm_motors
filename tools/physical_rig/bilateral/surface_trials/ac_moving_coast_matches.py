"""Pure bounded raw/typed join for moving-coast observations.

Use only after the caller has checked its ordinary independent proof. This
extra join preserves every matched acquisition and uses the time the second
half becomes available. It cannot replace native80, source or physical guards.
"""
from collections import deque
import math

from ac_moving_coast_policy import Sample, MS, integer

LIMIT = 64
FIELDS = ('native_position', 'velocity', 'torque', 'mos_temperature',
          'rotor_temperature')


class Matches:
    def __init__(self, identities, first_acquired):
        integer(first_acquired, 'first_acquired')
        if first_acquired < 0:
            raise ValueError('Negative acquisition horizon')
        self.first = first_acquired
        self.identities = {a: dict(identities[a]) for a in (1, 3)}
        # The selected model predicate is in native compact position codes.
        if any(i['direction'] != 1 or i['pmax'] != 12.5 or
               i['vmax'] != 50 or i['tmax'] != 10
               for i in self.identities.values()):
            raise ValueError('Selected native compact identity required')
        self.raw = {a: deque() for a in (1, 3)}
        self.typed = {a: deque() for a in (1, 3)}
        self.last = {kind: {} for kind in ('raw', 'typed')}
        self.counts = {}
        self.matched = {1: 0, 3: 0}
        self.wall = -1
        self.failure = None

    def _require(self, condition, reason):
        if not condition:
            self.failure = self.failure or reason
            raise ValueError(self.failure)

    def _clock(self, now):
        self._require(self.failure is None, self.failure)
        self._require(type(now) is int and now >= max(0, self.wall),
                      'Match callback clock is invalid or regressed')
        self.wall = now

    def _append(self, kind, axis, row, now):
        stamp = row['acquired']
        if stamp < self.first:
            return []
        self._require(0 <= now-stamp < 20*MS,
                      'Matched-input acquisition freshness20ms exceeded')
        self._require(axis not in self.last[kind] or
                      stamp > self.last[kind][axis],
                      'Match input acquisition duplicate/regression')
        self.last[kind][axis] = stamp
        queue = (self.raw if kind == 'raw' else self.typed)[axis]
        queue.append(row)
        self._require(len(queue) <= LIMIT, 'Unmatched input capacity exceeded')
        out = []
        while self.raw[axis] and self.typed[axis]:
            raw, typed = self.raw[axis][0], self.typed[axis][0]
            self._require(abs(raw['acquired']-typed['acquired']) <= 1,
                          'Raw/typed acquisition gap or mismatch')
            self._require(abs(raw['receive_time']-typed['receive_time']) <= 1e-9
                          and all(abs(raw[k]-typed[k]) <= 1e-9
                                  for k in FIELDS[:3])
                          and all(raw[k] == typed[k] for k in FIELDS[3:]),
                          'Raw/typed decoded payload mismatch')
            self._require(0 <= now-raw['acquired'] < 20*MS,
                          'Raw/typed join completed after freshness20ms')
            self.raw[axis].popleft(); self.typed[axis].popleft()
            self.matched[axis] += 1
            out.append((axis, Sample(raw['acquired'], now, raw['position_code'],
                                     raw['status'])))
        self.expire(now)
        return out

    def compact(self, frame, now):
        self._clock(now)
        if frame['can_id'] not in {i['master_id'] for i in self.identities.values()}:
            return []
        self._require(type(frame['received_steady']) is int and
                      frame['length'] == 8 and len(frame['data']) >= 8 and
                      not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')),
                      'Malformed selected compact frame')
        data = frame['data'][:8]
        self._require(all(type(b) is int and 0 <= b <= 255 for b in data),
                      'Invalid compact payload bytes')
        axis, status = data[0] & 15, data[0] >> 4
        if axis not in (1, 3) or (data[1] == 0 and data[2] in (0x33, 0x55, 0xaa)):
            return []
        if frame['received_steady'] < self.first:
            return []
        self._require(frame['can_id'] == self.identities[axis]['master_id']
                      and status == 1, 'Moving input raw axis/status changed')
        p = data[1]*256+data[2]
        v = data[3]*16+(data[4] >> 4)
        t = (data[4] & 15)*256+data[5]
        stamp = frame['received_steady']
        row = dict(acquired=stamp, receive_time=stamp*1e-9, position_code=p,
                   status=status, native_position=-12.5+p*25/65535,
                   velocity=-50+v*100/4095, torque=-10+t*20/4095,
                   mos_temperature=data[6], rotor_temperature=data[7])
        return self._append('raw', axis, row, now)

    def feedback(self, axis, row, now):
        self._clock(now)
        if axis not in (1, 3):
            return []
        self._require(type(axis) is int and row['motor_id'] == axis and
                      row['absolute_position_valid'] is True and
                      all(type(row[k]) in (int, float) and math.isfinite(row[k])
                          for k in ('receive_time', *FIELDS)) and
                      type(row['feedback_count']) is int,
                      'Invalid typed match input')
        stamp = round(row['receive_time']*1e9)
        if stamp < self.first:
            return []
        self._require(axis not in self.counts or
                      row['feedback_count'] == self.counts[axis]+1,
                      'Typed match feedback count gap/replay')
        self.counts[axis] = row['feedback_count']
        return self._append('typed', axis,
                            dict(acquired=stamp, **{k: row[k] for k in
                                 ('receive_time', *FIELDS)}), now)

    def expire(self, now):
        self._clock(now)
        for queues in (self.raw, self.typed):
            for queue in queues.values():
                self._require(not queue or 0 <= now-queue[0]['acquired'] < 20*MS,
                              'Unmatched compact/typed evidence expired20ms')
