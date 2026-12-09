import unittest
from types import SimpleNamespace

from withdrawal_acquisition_window import pending, expired


def proof(limit):
    return SimpleNamespace(failure=None, withdrawal_confirmed=None,
                           binding=SimpleNamespace(event_time=100.),
                           plan_started=74., plan_end=100., evidence_deadline=limit)


class AcquisitionWindowTests(unittest.TestCase):
    def test_priority_covers_each_original_bound_observation_window(self):
        for limit in (.004, .008, .020):
            with self.subTest(limit=limit):
                p = proof(limit)
                for now in (99.999, 100., 100. + limit):
                    self.assertTrue(pending(p, now))
                    self.assertFalse(expired(p, now))
                self.assertFalse(pending(p, 100. + limit + .000001))
                self.assertTrue(expired(p, 100. + limit + .000001))
        self.assertTrue(pending(proof(.008), 100.006))
        self.assertTrue(pending(proof(.020), 100.019))

    def test_success_and_latched_failure_end_priority(self):
        for key in ('failure', 'withdrawal_confirmed'):
            p = proof(.008)
            setattr(p, key, 'terminal')
            self.assertFalse(pending(p, 100.006))
            self.assertFalse(expired(p, 100.009))

    def test_no_event_uses_fixed_endpoint_without_inventing_received_evidence(self):
        p = proof(.008)
        p.binding = None
        self.assertTrue(pending(p, 100.006))
        self.assertFalse(expired(p, 100.009))
        p.plan_started = None
        self.assertFalse(pending(p, 100.006))

    def test_invalid_budget_or_clock_cannot_silently_extend_priority(self):
        for value in (0., -.01, .021, float('nan'), float('inf'), 8, True):
            with self.subTest(value=value), self.assertRaises(ValueError):
                pending(proof(value), 100.006)
        for value in (float('nan'), float('inf'), '100', True):
            self.assertFalse(pending(proof(.008), value))
            self.assertFalse(expired(proof(.008), value))


if __name__ == '__main__':
    unittest.main()
