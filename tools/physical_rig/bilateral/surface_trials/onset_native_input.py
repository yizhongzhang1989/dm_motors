"""Bound the diagnostic witness to fresh A output81 transactions.

This consumes native observer messages, not compact motor position/velocity.
Raw TX/RX equality is checked separately by the saved-data auditor.
"""
import math
import struct


class NativeInput:
    def __init__(self, start_ns, bus_epoch, source_id):
        self.start, self.bus_epoch, self.source_id = start_ns, bus_epoch, source_id
        self.cursor = 0
        self.epoch = None
        self.last = None

    def consume(self, observations, now):
        assert now >= self.start and len(observations) >= self.cursor
        consumed = []
        while self.cursor < len(observations):
            index = self.cursor
            row = observations[index]
            self.cursor += 1
            if row['axis'] != 1:
                continue
            v = row['value']
            if v['requested_steady'] < self.start:
                continue
            assert v['state'] == 1 and v['valid'] and not v['session_locked'], 'output81 incomplete'
            assert v['motor_id'] == 1 and v['task_id'] == 0 and v['register_address'] == 81 and v['sensor'] == 'output_encoder', 'output81 sensor'
            assert v['source_id'] == self.source_id and v['bus_epoch'] == self.bus_epoch, 'output81 source/session'
            assert (v['profile'], v['direction'], v['software_offset'], v['mapping_p'], v['mapping_v'], v['mapping_t']) == ('j4310_v12', 1., 0., 12.5, 50., 10.), 'output81 coordinate metadata'
            assert not v['device_sample_time_known'], 'unexpected device-time claim'
            assert type(v['observation_id']) is int and 0 < v['observation_id'] < 2**64
            assert type(v['observation_epoch']) is int and v['observation_epoch'] > 0
            if self.epoch is None:
                self.epoch = v['observation_epoch']
            assert v['observation_epoch'] == self.epoch, 'output81 context changed'
            times = [v[k] for k in ('requested_steady', 'tx_steady', 'rx_steady', 'completed_steady')]+[row['at'], now]
            assert times == sorted(times) and times[1] < times[2], 'output81 transaction order'
            assert times[3]-times[0] < 20000000 and times[4]-times[2] < 8000000 and now-times[2] < 20000000, 'output81 transaction freshness'
            assert math.isfinite(v['output_position']) and struct.unpack('<f', struct.pack('<I', v['raw_value']))[0] == v['output_position'], 'output81 payload'
            if self.last is not None:
                assert v['observation_id'] > self.last['observation_id'] and v['rx_steady'] > self.last['rx_steady'], 'output81 duplicate/reordered observation'
            self.last = v
            consumed.append(index)
        if self.last is not None:
            assert now-self.last['rx_steady'] < 20000000, 'output81 stream expired'
        else:
            assert now-self.start < 50000000, 'output81 startup expired'
        return consumed
