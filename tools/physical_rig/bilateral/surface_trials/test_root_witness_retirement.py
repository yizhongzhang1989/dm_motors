import copy
import unittest

from root_witness_retirement import classify, tail_ready


class WitnessRetirementTests(unittest.TestCase):
    def setUp(self):
        proof=dict(tail_started=1., tail_finished=3., sealed_at=3.01, duration=2., failure=None)
        self.parent=dict(execution_complete=True, failure=None,
            parent_stop_confirmed=True, parent_disabled_proof=proof,
            disabled_observation_end=3.01, lease_retirement=dict(success=True),
            monitor_result=dict(success=True, failure=None, stop_confirmed=True,
                disabled_proof=copy.deepcopy(proof), lease_retirement=dict(success=True)))
        self.witness=dict(passed=False, error="RuntimeError('broker witness error')",
            epoch=42, closed=3.05, status=[dict(value=dict(ready=False,
                observer_dropped=0, error='control owner heartbeat expired'))])
        self.outcome=dict(reaped=True, returncode=1)

    def score(self):
        return classify(self.parent, self.witness, self.outcome, 42)

    def fault(self):
        self.parent.update(execution_complete=False, failure='source guard abort')
        self.parent['monitor_result'].update(success=False, failure=dict(reason='Parent ABORT'))

    def test_normal_archive_exit(self):
        self.assertEqual(self.score(), 'normal_retirement')

    def test_completed_fault_stop_preserves_protocol_failure(self):
        self.fault()
        before=copy.deepcopy(self.parent)
        self.assertEqual(self.score(), 'fault_retirement_protocol_still_failed')
        self.assertEqual(self.parent, before)

    def test_reconstruction_does_not_replace_original_stop(self):
        self.fault();self.parent['parent_stop_confirmed']=False
        self.parent['independent_reconstruction_succeeded']=True
        self.assertIsNone(self.score())

    def test_missing_or_short_tail_rejected(self):
        for key in ('parent_disabled_proof', 'monitor'):
            with self.subTest(key=key):
                self.setUp();self.fault()
                proof=self.parent[key] if key!='monitor' else self.parent['monitor_result']['disabled_proof']
                proof.update(tail_finished=1.02, duration=.02, sealed_at=1.03)
                self.assertIsNone(self.score())

    def test_inconsistent_failure_flags_rejected(self):
        self.parent['failure']='failure despite complete flag'
        self.assertIsNone(self.score())

    def test_early_or_wrong_epoch_witness_rejected(self):
        self.witness['closed']=3.0
        self.assertIsNone(self.score())
        self.witness.update(closed=3.05, epoch=43)
        self.assertIsNone(self.score())

    def test_dropped_observations_and_unreaped_witness_rejected(self):
        self.witness['status'][0]['value']['observer_dropped']=1
        self.assertIsNone(self.score())
        self.setUp();self.outcome['reaped']=False
        self.assertIsNone(self.score())

    def test_ready_event_requires_a_completed_tail_timestamp(self):
        for kind in ('NORMAL_TAIL_READY', 'FAULT_TAIL_READY'):
            self.assertTrue(tail_ready([dict(type=kind,time=3.1,tail_finished=3.)]))
            self.assertFalse(tail_ready([dict(type=kind,time=3.1)]))
        self.assertFalse(tail_ready([dict(type='FAILURE',time=3.1,tail_finished=3.)]))


if __name__ == '__main__':
    unittest.main()
