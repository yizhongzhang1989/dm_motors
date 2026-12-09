"""Keep the first identical selected NEUTRAL reply across two DDS readers.

This is delivery deduplication only. The original C26 source/request/raw-wire
proof and its deadlines still decide whether the reply can authorize anything.
No ROS, motor I/O, clock conversion, late-evidence promotion or timer extension.
"""
import copy
import math


class FirstNeutralReply:
    REQUEST_ID = 1 << 62
    FIELDS = ('client_id', 'request_id', 'kind', 'success', 'operation_ids',
              'operation_id', 'state', 'address', 'raw_value', 'ready',
              'message', 'target_sequence', 'source_stamp_ns')

    def __init__(self, source):
        if not isinstance(source, str) or not source:
            raise ValueError('Selected C source is required')
        self.source = source
        self.first = None
        self.duplicates = 0
        self.best_effort_seen = None

    def selected(self, row):
        return (row.get('client_id') == self.source and row.get('kind') == 2
                and row.get('request_id') == self.REQUEST_ID)

    def accept(self, row, now):
        if not self.selected(row):
            return True  # Preserve every existing reliable callback path.
        if not math.isfinite(now) or now < 0:
            raise ValueError('Invalid reply observation time')
        payload = {key: copy.deepcopy(row[key]) for key in self.FIELDS}
        if type(payload['source_stamp_ns']) is not int or payload['source_stamp_ns'] <= 0:
            raise ValueError('Invalid source reply timestamp')
        if self.first is None:
            self.first = dict(observed_at=now, payload=payload)
            return True  # A failed ACK is still delivered to the original rejection.
        if now < self.first['observed_at'] or payload != self.first['payload']:
            raise ValueError('Conflicting or regressed selected NEUTRAL reply')
        self.duplicates += 1
        return False

    def report(self):
        return dict(first=copy.deepcopy(self.first), duplicates=self.duplicates,
                    best_effort_seen=self.best_effort_seen,
                    scope='First identical selected NEUTRAL reply only; original proof/deadlines apply')
