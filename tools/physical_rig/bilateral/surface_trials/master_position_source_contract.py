"""Independent, offline selected-target verifier for the experimental component.

This does not replace the live parent, monitor, raw route binding or STOP path.
Each input row must first be joined to an independently recorded raw frame.
"""
import math

BIN = 25 / 65535
KP, KD = 82.5 * 500 / 4095, 1638.5 * 5 / 4095


def decode_a(row):
    frame = bytes.fromhex(row['hex'])
    if (len(frame) != 8 or frame[0] != 0x11 or max(frame[6:]) >= 48):
        raise ValueError('A identity/status/temperature')
    velocity = ((frame[3] << 4) | (frame[4] >> 4)) * 100 / 4095 - 50
    if abs(velocity) > .5:
        raise ValueError('A speed')
    return ((frame[1] << 8) | frame[2]) * 25 / 65535 - 12.5


def codes(position):
    if not math.isfinite(position) or not -12.5 <= position <= 12.5:
        raise ValueError('Native range')
    return [int((position + 12.5) / 25 * 65535), 2047, 82, 1638, 2047]


class SelectedTargetVerifier:
    """One finite instance with a frozen entry and ordered raw sample evidence."""
    def __init__(self, entry):
        self.start = self.previous_time = entry['start']
        self.epoch = entry['epoch']
        self.origin_c = entry['origin']
        self.origin_a = decode_a(entry)
        self.previous = {k: entry[k] for k in ('rx', 'delivery', 'hex', 'epoch')}
        self.delta = 0.
        self.seen = self.withdrawn = False
        self._fresh(entry, self.start)

    def _fresh(self, row, now):
        if (row['epoch'] != self.epoch or not 0 < row['rx'] <= row['delivery'] <= now
                or now - row['rx'] >= 6_000_000):
            raise ValueError('A identity/freshness')

    def selected(self, row):
        try:
            now = row['now']
            if (self.withdrawn or row['withdraw'] or now < self.start
                    or now - self.start >= 26_000_000_000):
                raise ValueError('Source withdrawal/endpoint')
            if (now < self.previous_time or now - self.previous_time >= 6_000_000
                    or (self.seen and now == self.previous_time)):
                raise ValueError('Call chronology')
            self._fresh(row, now)
            new = {k: row[k] for k in ('rx', 'delivery', 'hex', 'epoch')}
            if (new['rx'] < self.previous['rx'] or new['delivery'] < self.previous['delivery']
                    or (new['rx'] == self.previous['rx'] and new != self.previous)):
                raise ValueError('Sample chronology')
            reference = self.origin_a - (row['planned'] - self.origin_c)
            error = decode_a(row) - reference
            desired = min(.015, max(-.015, error))
            allowance = .020 * (now - self.previous_time) * 1e-9
            delta = self.delta + min(allowance, max(-allowance, desired - self.delta))
            position = row['planned'] + delta
            selected = codes(position)
            if abs(delta) > .015 or abs(delta - self.delta) > allowance + 1e-16:
                raise ValueError('Correction cap/slew')
            self.delta, self.previous, self.previous_time = delta, new, now
            self.seen = True
            return dict(reference_a=reference, error=error, correction=delta,
                        position=position, codes=selected)
        except ValueError:
            self.withdrawn = True
            raise

    def accept(self, row, decision):
        selected = self.selected(row)
        if any(decision[k] != v for k, v in selected.items()):
            self.withdrawn = True
            raise ValueError('Exact selected target mismatch')
        return selected


def read_input(path):
    lines = path.read_text().splitlines()
    start, epoch, origin, rx, delivery, raw = lines[0].split()
    entry = dict(start=int(start), epoch=int(epoch), origin=float(origin),
                 rx=int(rx), delivery=int(delivery), hex=raw)
    rows = []
    for line in lines[1:]:
        now, epoch, rx, delivery, raw, planned, cp, cv, age, withdraw = line.split()
        rows.append(dict(now=int(now), epoch=int(epoch), rx=int(rx),
                         delivery=int(delivery), hex=raw, planned=float(planned),
                         cp=float(cp), cv=float(cv), age=float(age), withdraw=int(withdraw)))
    return entry, rows
