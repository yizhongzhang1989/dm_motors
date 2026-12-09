import copy
from collections import deque
from types import SimpleNamespace as NS
import unittest

from contact_binding_diagnostics import derive
from contact_release_trigger import Observation


class Binding:
    def __init__(self):
        self.failure = 'Independent release packets absent by event+4ms'
        self.proposal = dict(host_time=1., axes={str(a): dict(samples=10, last_feedback_count=50)
                                               for a in (1, 2, 3)})
        self.last_clock = 1.0041
        self.witness = NS(near=None, histories={a: deque(
            Observation(a, n, .9+n*.002, .9+n*.002, n*.001, True, True)
            for n in range(1, 51)) for a in (1, 2, 3)})

    def report(self):
        return dict(failure=self.failure, verified=None, proposal=copy.deepcopy(self.proposal))


class DiagnosticsTest(unittest.TestCase):
    def test_missing_endpoint_identifies_axis_without_inventing_loss(self):
        b = derive(Binding)(); b.witness.histories[2].pop()
        r = b.report()['failed_witness_cache']
        self.assertEqual(r['axes']['2']['missing_sequences'], [50])
        self.assertEqual(r['axes']['1']['missing_sequences'], [])
        self.assertIsNone(b.report()['verified'])

    def test_packet_after_deadline_is_retained_as_late(self):
        b = derive(Binding)(); old = b.witness.histories[1].pop()
        b.witness.histories[1].append(Observation(1, 50, old.receive_time, 1.0042, .05, True, True))
        r = b.report()['failed_witness_cache']['axes']['1']
        self.assertEqual(r['missing_sequences'], [])
        self.assertEqual(r['late_sequences'], [50])

    def test_absent_near_witness_is_explicit(self):
        b = derive(Binding)()
        self.assertIsNone(b.report()['failed_witness_cache']['near'])

    def test_older_gap_is_visible_even_when_recent_interval_complete(self):
        b = derive(Binding)()
        b.witness.histories[3] = deque(p for p in b.witness.histories[3] if p.sequence != 20)
        r = b.report()['failed_witness_cache']['axes']['3']
        self.assertEqual(r['missing_sequences'], [])
        self.assertEqual(r['longer_window']['gap_after_sequences'], [19])

    def test_healthy_report_is_unchanged(self):
        b = derive(Binding)(); b.failure = None
        self.assertEqual(b.report(), Binding.report(b))

    def test_malformed_proposal_cannot_hide_original_failure(self):
        b = derive(Binding)()
        for bad in (None, {}, {'host_time': float('nan')}, {'host_time': 1., 'axes': {'1': None}}):
            b.proposal = bad
            r = b.report()
            self.assertEqual(r['failure'], b.failure)
            self.assertFalse(r['failed_witness_cache']['available'])

    def test_reporting_does_not_change_cache_or_binding(self):
        b = derive(Binding)(); before = copy.deepcopy(vars(b))
        b.report()
        self.assertEqual(vars(b), before)


if __name__ == '__main__':
    unittest.main()
