import copy
import unittest
from snapshot_raw_lineage import join


class LineageTest(unittest.TestCase):
    def rows(self):
        frames = [(t, dict(data=[2, 127, 255, 127, 247, 255, 28, 29])) for t in (100_000, 200_000, 300_000, 400_000)]
        states = [dict(host_ns=t+50_000, value=dict(feedback_count=10+i, feedback_receive_time=t/1e9,
                  motor_id=2, status=0, position=0., velocity=0., torque=0., target_active=False)) for i, (t, _) in enumerate(frames)]
        return states, frames

    def test_exact_timestamp_path(self):
        s, f = self.rows(); r = join(s, f)
        self.assertEqual(r['exact_timestamp_states'], 4)

    def test_explicit_cycle_clamp_with_two_counter_anchors(self):
        s, f = self.rows(); s[1]['value']['feedback_receive_time'] = .00015
        with self.assertRaises(AssertionError): join(s, f)
        r = join(s, f, True)
        self.assertEqual(r['cycle_clamped_states'][0]['difference_ns'], 50_000)

    def test_raw_loss_or_counter_change_rejected(self):
        s, f = self.rows()
        with self.assertRaises(AssertionError): join(s, f[:1]+f[2:], True)
        s[2]['value']['feedback_count'] += 1
        with self.assertRaises(AssertionError): join(s, f, True)

    def test_timestamp_outside_adjacent_raw_interval_rejected(self):
        for stamp in (.00005, .00025):
            s, f = self.rows(); s[1]['value']['feedback_receive_time'] = stamp
            with self.assertRaises(AssertionError): join(s, f, True)

    def test_changed_payload_or_state_not_exempted(self):
        s, f = self.rows(); s[1]['value']['feedback_receive_time'] = .00015
        changed = copy.deepcopy(f); changed[1][1]['data'][2] = 254
        with self.assertRaises(AssertionError): join(s, changed, True)
        s[1]['value']['velocity'] = .1
        with self.assertRaises(AssertionError): join(s, f, True)

    def test_endpoint_clamp_and_stale_delivery_rejected(self):
        s, f = self.rows(); s[0]['value']['feedback_receive_time'] = .00005
        with self.assertRaises(AssertionError): join(s, f, True)
        s, f = self.rows(); s[1]['value']['feedback_receive_time'] = .00015; s[1]['host_ns'] = 21_000_000
        with self.assertRaises(AssertionError): join(s, f, True)

    def test_noisy_effort_requires_exact_bound_mapping_decode(self):
        s, f = self.rows(); s[1]['value']['feedback_receive_time'] = .00015
        for row in s:
            row['value'].update(velocity=2047*100/4095-50, torque=2047*20/4095-10)
        f[1][1]['data'][5] = 254; s[1]['value']['torque'] = 2046*20/4095-10
        with self.assertRaises(AssertionError): join(s, f, True)
        mapping = dict(direction=1, vmax=50, tmax=10)
        self.assertEqual(len(join(s, f, True, mapping)['cycle_clamped_states']), 1)
        s[1]['value']['torque'] += .001
        with self.assertRaises(AssertionError): join(s, f, True, mapping)

    def moving_rows(self):
        s, f = self.rows()
        for i, (row, (_, frame)) in enumerate(zip(s, f)):
            code = 32767+i; frame['data'][1:3] = [code >> 8, code & 255]
            row['value'].update(position=code*25/65535-12.5+5.,
                                velocity=2047*100/4095-50, torque=2047*20/4095-10)
        s[1]['value']['feedback_receive_time'] = .00015
        return s, f, dict(direction=1, pmax=12.5, vmax=50, tmax=10)

    def test_moving_clamp_requires_all_exact_anchor_payloads(self):
        s, f, mapping = self.moving_rows()
        r = join(s, f, True, mapping)
        self.assertAlmostEqual(r['absolute_coordinate_offset'], 5.)
        self.assertTrue(r['cycle_clamped_states'][0]['payload_decoded'])
        self.assertEqual(r['counter_to_raw_offset'], -10)
        for row_index, field in ((1, 'position'), (1, 'velocity'), (2, 'torque'), (3, 'position')):
            bad = copy.deepcopy(s); bad[row_index]['value'][field] += .001
            with self.subTest(row=row_index, field=field), self.assertRaises(AssertionError):
                join(bad, f, True, mapping)

    def test_moving_clamp_wrong_mapping_or_target_transition_rejected(self):
        s, f, mapping = self.moving_rows()
        for key in ('pmax', 'vmax', 'tmax', 'direction'):
            bad = dict(mapping); bad[key] *= 2
            with self.subTest(mapping=key), self.assertRaises(AssertionError): join(s, f, True, bad)
        s[1]['value']['target_active'] = True
        with self.assertRaises(AssertionError): join(s, f, True, mapping)


if __name__ == '__main__':
    unittest.main()
