import unittest
from types import SimpleNamespace

from root_disabled_stop import observe_stop, drain_frames, StopObservationError


class Fixture:
    def __init__(self, good_at=1, missing=False, reply=True, stuck=False):
        self.now = 1_000_000_000
        self.latest = {}
        self.calls = []
        self.drains = 0
        self.good_at = good_at
        self.missing = missing
        self.reply = reply
        self.stuck = stuck

    def request(self):
        self.calls.append(self.now)
        return SimpleNamespace(done=lambda: not self.stuck,
                               result=lambda: SimpleNamespace(success=self.reply, message='STOP'))

    def pump(self):
        self.now += 1_000_000

    def drain(self):
        self.drains += 1
        # Old queued feedback cannot pass merely because delivery happened now.
        stamp = self.now if len(self.calls) >= self.good_at else 900_000_000
        self.latest.update({axis: dict(ns=stamp) for axis in ((1, 2) if self.missing else (1, 2, 3))})

    def verify(self, now, sent):
        if set(self.latest) != {1, 2, 3} or not all(
                sent < row['ns'] <= now and now-row['ns'] < 20_000_000
                for row in self.latest.values()):
            raise ValueError('missing or stale raw')
        return dict(self.latest)

    def run(self, verify=None):
        return observe_stop(request=self.request, pump=self.pump, drain=self.drain,
                            verify=verify or self.verify, latest=self.latest,
                            clock=lambda: self.now)


class Tests(unittest.TestCase):
    def test_drain_preserves_queued_objects_and_finishes(self):
        from contextlib import nullcontext
        rows = [dict(ns=1), dict(ns=2)]
        queue = iter([(row, None) for row in rows] + [None])
        handle = nullcontext()
        handle.take_message = lambda *_: next(queue)
        sub = SimpleNamespace(handle=handle, msg_type=object, raw=False)
        got = []
        drain_frames(sub, got.append)
        self.assertEqual(got, rows)
        self.assertIs(got[0], rows[0])

    def test_continuously_full_queue_is_bounded(self):
        from contextlib import nullcontext
        handle = nullcontext()
        handle.take_message = lambda *_: ({'ns': 1}, None)
        sub = SimpleNamespace(handle=handle, msg_type=object, raw=False)
        got = []
        with self.assertRaises(RuntimeError): drain_frames(sub, got.append)
        self.assertEqual(len(got), 8192)

    def test_initial_fresh_burst(self):
        f = Fixture(); r = f.run()
        self.assertEqual(len(r['calls']), 1)
        self.assertEqual(set(r['raw_disabled']), {1, 2, 3})
        self.assertGreater(f.drains, 0)

    def test_repeat_after_stale_burst(self):
        f = Fixture(good_at=3); r = f.run()
        self.assertEqual(len(f.calls), 3)
        self.assertEqual(f.calls[1]-f.calls[0], 10_000_000)
        self.assertEqual(r['deadline_ns']-r['broker_stop_sent_ns'], 500_000_000)

    def test_missing_axis_does_not_extend_deadline(self):
        f = Fixture(missing=True)
        with self.assertRaises(StopObservationError) as c: f.run()
        self.assertEqual(f.now-f.calls[0], 500_000_000)
        self.assertEqual(len(f.calls), 50)
        self.assertEqual(c.exception.diagnostics['last_rejection'], 'missing or stale raw')

    def test_stale_feedback_does_not_become_fresh_on_delivery(self):
        f = Fixture(good_at=100)
        with self.assertRaises(StopObservationError): f.run()
        self.assertTrue(all(row['ns'] < f.calls[0] for row in f.latest.values()))

    def test_negative_service_reply_stops_immediately(self):
        f = Fixture(reply=False)
        with self.assertRaises(StopObservationError): f.run()
        self.assertEqual(len(f.calls), 1)
        self.assertEqual(f.now-f.calls[0], 1_000_000)

    def test_unanswered_service_never_overlaps_requests(self):
        f = Fixture(stuck=True)
        with self.assertRaises(StopObservationError): f.run()
        self.assertEqual(len(f.calls), 1)
        self.assertEqual(f.now-f.calls[0], 500_000_000)

    def test_slow_verifier_cannot_renew_deadline(self):
        f = Fixture()
        def slow(now, sent):
            result = f.verify(now, sent)
            f.now += 500_000_000
            return result
        with self.assertRaises(StopObservationError): f.run(slow)
        self.assertEqual(len(f.calls), 1)

    def test_transport_exception_retains_diagnostics(self):
        f = Fixture()
        def fail(): raise RuntimeError('lost service')
        f.request = lambda: SimpleNamespace(done=lambda: True, result=fail)
        with self.assertRaises(StopObservationError) as c: f.run()
        self.assertIn('lost service', c.exception.diagnostics['calls'][0]['error'])


if __name__ == '__main__':
    unittest.main()
