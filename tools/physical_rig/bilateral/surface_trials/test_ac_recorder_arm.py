import copy
import unittest
from ac_independent_recorder import Evidence
from ac_recorder_arm import RecordingArm, validate_ack


class ArmTests(unittest.TestCase):
    def fixture(self):
        evidence, guard = Evidence(), RecordingArm()
        for axis in (1, 2, 3):
            for i in range(111):
                row = dict(axis=axis, host_time=1.+i*.002, receive_time=1.+i*.002,
                           feedback_count=200+i, target_active=False, absolute_position_valid=True)
                evidence.record('feedback', row); guard.observe('feedback', row)
            row = dict(axis=axis, host_time=1.220, phase=0, status=0, target_active=False)
            evidence.record('state', row); guard.observe('state', row)
        guard.request(1.219, 1.219)
        return evidence, guard

    def test_complete_history_one_use(self):
        e, g = self.fixture(); ack = g.poll(e, [], 1.221)
        self.assertTrue(validate_ack(ack, 1.219, 1.222))
        self.assertIsNone(g.poll(e, [], 1.223))
        with self.assertRaises(ValueError):g.request(1.223, 1.223)

    def test_discovery_ready_is_current_but_not_arm_permission(self):
        e, g = self.fixture()
        self.assertTrue(g.ready(e, [], 1.221))
        g.feedback['3']['receive_time'] = 1.010
        self.assertFalse(g.ready(e, [], 1.221))
        g.feedback['3']['receive_time'] = 1.220
        e.feedback['2']['counter']['feedback_count']['missing'] = 1
        self.assertTrue(g.ready(e, [], 1.221))
        with self.assertRaises(ValueError):g.poll(e, [], 1.221)

    def test_historical_gap_never_recovered_by_clean_tail(self):
        for field in ('missing', 'duplicates', 'backwards'):
            e, g = self.fixture();e.feedback['1']['counter']['feedback_count'][field] = 1
            with self.subTest(field=field), self.assertRaises(ValueError):g.poll(e, [], 1.221)

    def test_active_axis_and_other_quality_fail(self):
        for kind, field, value in [('feedback', 'target_active', True), ('state', 'phase', 2), ('state', 'status', 1)]:
            e, g = self.fixture();getattr(g, 'feedback' if kind == 'feedback' else 'states')['2'][field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):g.poll(e, [], 1.221)
        e, g = self.fixture()
        with self.assertRaises(ValueError):g.poll(e, ['foreign source'], 1.221)

    def test_postrequest_feedback_and_fixed_deadline(self):
        e, g = self.fixture();g.feedback['3']['receive_time'] = 1.218
        self.assertIsNone(g.poll(e, [], 1.221))
        with self.assertRaises(ValueError):g.poll(e, [], 1.420)

    def test_ack_rejects_stale_missing_axis_gaps_and_future(self):
        e, g = self.fixture();ack = g.poll(e, [], 1.221)
        for mutate in (lambda a:a['axes'].pop('2'),
                       lambda a:a['axes']['1'].update(count=110),
                       lambda a:a['axes']['3'].update(last_acquired=1.222),
                       lambda a:a.update(request_sent=1.218),
                       lambda a:a.update(whole_recording_continuous=False)):
            bad = copy.deepcopy(ack);mutate(bad)
            with self.assertRaises(ValueError):validate_ack(bad, 1.219, 1.222)
        with self.assertRaises(ValueError):validate_ack(ack, 1.219, 1.241)


if __name__ == '__main__':unittest.main()
