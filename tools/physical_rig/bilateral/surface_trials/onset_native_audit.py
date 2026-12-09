"""Independent saved-data lineage for native output witness decisions."""
import math
import struct
from output_motion_review import OutputMotionReview


def receive_index(rows):
    """Independent virtual devices may timestamp distinct frames in one ns."""
    rows = list(rows)
    index = {(r['ns'], r['id'], tuple(r['data'])): r for r in rows}
    assert len(index) == len(rows), 'Duplicate exact received-frame identity'
    return index


def native_response(index, receive, axis, raw_value):
    assert type(raw_value) is int and 0 <= raw_value < 2**32
    payload = (axis, 0, 51, 81, *raw_value.to_bytes(4, 'little'))
    key = (receive, 0, payload)
    assert key in index, 'Missing exact native timestamp/axis/register/payload frame'
    return index[key]


class NativeAudit:
    def __init__(self, records, start, epoch, source, direction, tx, rx):
        self.candidates = [(i, r) for i, r in enumerate(records['observations'])
                           if r['axis'] == 1 and r['value']['requested_steady'] >= start]
        assert all(b[1]['at'] >= a[1]['at'] for a, b in zip(self.candidates, self.candidates[1:]))
        self.start, self.bus_epoch, self.source = start, epoch, source
        self.tx = tx
        self.rx = receive_index(rx.values() if isinstance(rx, dict) else rx)
        self.cursor = 0
        self.last = None
        self.context = None
        self.reference = OutputMotionReview(start*1e-9, -direction)
        self.maximum_age_ns = 0

    def consume(self, now, indices, policy):
        expected = []
        while self.cursor < len(self.candidates) and self.candidates[self.cursor][1]['at'] <= now:
            index, row = self.candidates[self.cursor]
            self.cursor += 1
            expected.append(index)
            v = row['value']
            assert v['state'] == 1 and v['valid'] and not v['session_locked']
            assert (v['motor_id'], v['task_id'], v['register_address'], v['sensor'], v['source_id']) == (1, 0, 81, 'output_encoder', self.source)
            assert v['bus_epoch'] == self.bus_epoch and not v['device_sample_time_known']
            assert (v['profile'], v['direction'], v['software_offset'], v['mapping_p'], v['mapping_v'], v['mapping_t']) == ('j4310_v12', 1., 0., 12.5, 50., 10.)
            assert v['observation_id'] > 0 and v['observation_epoch'] > 0
            if self.context is None:
                self.context = v['observation_epoch']
            assert v['observation_epoch'] == self.context
            assert self.start <= v['requested_steady'] <= v['tx_steady'] < v['rx_steady'] <= v['completed_steady'] <= row['at'] <= now
            assert v['completed_steady']-v['requested_steady'] < 20000000
            assert row['at']-v['rx_steady'] < 8000000 and now-v['rx_steady'] < 20000000
            request = self.tx[v['tx_steady']]
            response = native_response(self.rx, v['rx_steady'], 1, v['raw_value'])
            assert request['id'] == 2047 and request['data'] == [1, 0, 51, 81, 0, 0, 0, 0]
            assert response['id'] == 0 and response['data'][:4] == [1, 0, 51, 81]
            payload = bytes(response['data'][4:])
            assert struct.unpack('<I', payload)[0] == v['raw_value']
            assert math.isfinite(v['output_position']) and struct.unpack('<f', payload)[0] == v['output_position']
            if self.last:
                assert v['observation_id'] > self.last['observation_id'] and v['rx_steady'] > self.last['rx_steady']
            policy.observe_output(v['rx_steady']*1e-9, v['observation_id'], v['output_position'])
            self.reference.observe(v['rx_steady']*1e-9, v['observation_id'], v['output_position'])
            self.last = v
        assert indices == expected, 'Native witness must use every new source observation exactly once'
        if self.last:
            age = now-self.last['rx_steady']
            assert 0 <= age < 20000000
            self.maximum_age_ns = max(self.maximum_age_ns, age)
        else:
            assert 0 <= now-self.start < 50000000
