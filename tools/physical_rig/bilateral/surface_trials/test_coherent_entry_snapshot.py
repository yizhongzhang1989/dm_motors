"""Entry availability must not hide a changed pose or restart a trial."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from bind_unloaded_active import bind, validate_identifiers
from coherent_entry_snapshot import acquire
from passive_return_entry import SampleSeparationError
import test_static_held_entry as fixture
import static_held_entry as static
import unloaded_task_context as context


class CoherentAcquisitionTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name)/'acquisition'

    def result(self):
        return json.loads((self.directory/'RESULT.json').read_text())

    def test_only_coherence_retries_and_all_samples_are_retained(self):
        fresh = Mock(side_effect=[{'number': 1}, {'number': 2}])
        verify = Mock(side_effect=[SampleSeparationError('skew'), True])
        self.assertEqual(acquire(fresh, verify, self.directory), {'number': 2})
        result = self.result()
        self.assertTrue(result['passed'])
        self.assertEqual(len(result['attempts']), 2)
        self.assertEqual(json.loads((self.directory/'snapshot-1.json').read_text()), {'number': 1})
        with self.assertRaises(FileExistsError):
            acquire(fresh, verify, self.directory)
        self.assertEqual(fresh.call_count, 2)

    def test_pose_fault_and_provenance_errors_are_not_retried(self):
        fresh = Mock(return_value={'number': 1})
        verify = Mock(side_effect=ValueError('pose drift'))
        with self.assertRaisesRegex(ValueError, 'pose drift'):
            acquire(fresh, verify, self.directory)
        self.assertEqual(fresh.call_count, 1)
        self.assertFalse(self.result()['passed'])
        self.assertFalse(self.result()['attempts'][0]['coherence_only'])

    def test_fresh_failure_is_retained_and_not_retried(self):
        fresh = Mock(side_effect=TimeoutError('HTTP timeout'))
        with self.assertRaisesRegex(TimeoutError, 'HTTP timeout'):
            acquire(fresh, Mock(), self.directory)
        self.assertEqual(fresh.call_count, 1)
        self.assertEqual(len(self.result()['attempts']), 1)

    def test_three_incoherent_reads_close_without_fourth(self):
        fresh = Mock(return_value={})
        with self.assertRaisesRegex(SampleSeparationError, 'three'):
            acquire(fresh, Mock(side_effect=SampleSeparationError('skew')), self.directory)
        self.assertEqual(fresh.call_count, 3)
        self.assertFalse(self.result()['passed'])

    def test_total_deadline_reserves_existing_two_second_read(self):
        now = [0.]
        def verify(_):
            now[0] = 4.1
            raise SampleSeparationError('skew')
        fresh = Mock(return_value={})
        with self.assertRaisesRegex(TimeoutError, 'remaining budget'):
            acquire(fresh, verify, self.directory, clock=lambda: now[0])
        self.assertEqual(fresh.call_count, 1)
        self.assertEqual(self.result()['deadline'], 6.)

    def test_late_valid_sample_does_not_pass(self):
        now = [0.]
        def fresh():
            now[0] = 6.01
            return {}
        verify = Mock()
        with self.assertRaisesRegex(TimeoutError, 'deadline'):
            acquire(fresh, verify, self.directory, clock=lambda: now[0])
        verify.assert_not_called()
        self.assertFalse(self.result()['passed'])

    def test_original_entry_path_remains_single_read(self):
        wrapper = Mock(); wrapper.fresh.return_value = {'old': True}
        with patch.object(context, 'configuration', return_value=dict(role='passive', profile={})), \
             patch.object(context, 'verify_entry') as verify:
            self.assertEqual(context.entry_snapshot(wrapper, 'trial'), {'old': True})
        wrapper.fresh.assert_called_once(); verify.assert_called_once()

    def test_identifiers_rejected_before_binding_reads_or_writes(self):
        for session, source in [('held_AB800', 'held_AB800_C'), ('s'*16, 'x'*15),
                                ('s'*129, 'x'*16), ('s'*16, 'bad/source'+'x'*16),
                                ('s'*16, '中'*16)]:
            with self.subTest(session=session, source=source), self.assertRaises(ValueError):
                bind(task=self.directory, runtime='/none', profile_ref={}, launch_pins_ref={},
                     templates={}, observations={}, source_environment={}, session=session, c_source=source)
            self.assertFalse(self.directory.exists())
        validate_identifiers('direct_held_AB801_session1610', 'direct_held_AB801_C_source1610')


class StaticSkewAndDriftTest(fixture.StaticHeldEntryTest):
    def test_no_positioning_call_can_be_declared(self):
        self.phase['maximum_B_calls'] = 0
        self.prepare()
        self.assertTrue(static.verify(self.initial, self.profile())['passed'])

    def test_incoherence_cannot_mask_pose_drift(self):
        profile = self.profile()
        current = self.shift(3, 0)
        now = current['checked_at']
        current['snapshot']['8081']['state']['feedback_receive_time'] = now-.014
        current['snapshot']['8088']['state']['feedback_receive_time'] = now-.002
        with self.assertRaisesRegex(ValueError, 'drift') as error:
            static.verify(current, profile)
        self.assertNotIsInstance(error.exception, SampleSeparationError)

    def test_valid_pose_with_skew_remains_rejected(self):
        profile = self.profile()
        current = copy.deepcopy(self.initial)
        now = current['checked_at']
        current['snapshot']['8081']['state']['feedback_receive_time'] = now-.014
        current['snapshot']['8088']['state']['feedback_receive_time'] = now-.002
        with self.assertRaises(SampleSeparationError):
            static.verify(current, profile)


if __name__ == '__main__':
    unittest.main()
