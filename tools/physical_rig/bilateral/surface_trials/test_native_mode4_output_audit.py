import copy
import struct
import unittest
from native_mode4_output_audit import audit_output


class TestOutputAudit(unittest.TestCase):
    def case(self):
        raw = struct.unpack('<I', struct.pack('<f', 11.2))[0]
        value = dict(source_id='source', bus_epoch=123, motor_id=3, register_address=81,
                     sensor='output_encoder', device_sample_time_known=False, direction=1.,
                     software_offset=0., observation_id=1, observation_epoch=2, task_id=10,
                     state=1, valid=True, session_locked=False, requested_steady=1_002_000_000,
                     tx_steady=1_003_000_000, rx_steady=1_004_000_000, completed_steady=1_005_000_000,
                     raw_value=raw, output_position=struct.unpack('<f', struct.pack('<I', raw))[0])
        rows = [dict(kind='output81', value=value),
                dict(kind='RX', value=dict(id=0, ns=value['rx_steady'],
                     data=[3, 0, 51, 81] + list(struct.pack('<I', raw)))),
                dict(kind='TX', value=dict(id=2047, ns=value['tx_steady'],
                     data=[3, 0, 51, 81, 0, 0, 0, 0]))]
        proof = dict(fc_ns=1_000_000_000, fd_ns=2_000_000_000, task_id=10)
        return rows, proof

    def test_callback_order_does_not_replace_acquisition_order(self):
        rows, proof = self.case()
        result = audit_output(rows, 'source', 123, proof)
        self.assertEqual(result['valid'], 1)
        self.assertFalse(result['device_sample_time_known'])
        self.assertFalse(result['tracking_pass_claimed'])

    def test_missing_or_duplicate_raw_witness_rejected(self):
        for remove in (1, 2):
            rows, proof = self.case()
            del rows[remove]
            with self.assertRaises(ValueError): audit_output(rows, 'source', 123, proof)
        rows, proof = self.case(); rows.append(copy.deepcopy(rows[1]))
        with self.assertRaises(ValueError): audit_output(rows, 'source', 123, proof)

    def test_source_sensor_epoch_and_value_cannot_be_substituted(self):
        for key, bad in [('source_id', 'other'), ('bus_epoch', 124), ('register_address', 80),
                         ('motor_id', 2), ('sensor', 'motor'), ('output_position', 0.),
                         ('raw_value', 0), ('device_sample_time_known', True),
                         ('direction', -1.), ('software_offset', 1.)]:
            rows, proof = self.case(); rows[0]['value'][key] = bad
            with self.subTest(key=key), self.assertRaises(ValueError):
                audit_output(rows, 'source', 123, proof)

    def test_late_or_reversed_or_post_stop_value_rejected(self):
        for key, bad in [('requested_steady', 1_004_000_000), ('rx_steady', 1_002_000_000),
                         ('completed_steady', 1_023_000_000), ('completed_steady', 2_000_000_000)]:
            rows, proof = self.case(); rows[0]['value'][key] = bad
            with self.subTest(key=key), self.assertRaises(ValueError):
                audit_output(rows, 'source', 123, proof)

    def test_terminal_identity_and_invalid_value_cannot_be_reused(self):
        rows, proof = self.case(); rows.append(copy.deepcopy(rows[0]))
        with self.assertRaises(ValueError): audit_output(rows, 'source', 123, proof)
        rows, proof = self.case(); rows[0]['value'].update(state=3, valid=False)
        result = audit_output(rows, 'source', 123, proof)
        self.assertEqual(result['valid'], 0); self.assertEqual(result['terminal_counts'], {3: 1})
        rows[0]['value']['valid'] = True
        with self.assertRaises(ValueError): audit_output(rows, 'source', 123, proof)

    def test_task_handover_requires_a_new_epoch(self):
        rows, proof = self.case(); second = copy.deepcopy(rows[0])
        second['value'].update(observation_id=2, task_id=0, state=3, valid=False)
        rows.append(second)
        with self.assertRaises(ValueError): audit_output(rows, 'source', 123, proof)
        second['value']['observation_epoch'] = 3
        self.assertEqual(audit_output(rows, 'source', 123, proof)['valid'], 1)

    def test_empty_telemetry_cannot_become_a_tracking_pass(self):
        _, proof = self.case(); result = audit_output([], 'source', 123, proof)
        self.assertEqual(result['valid'], 0); self.assertFalse(result['tracking_pass_claimed'])


if __name__ == '__main__': unittest.main()
