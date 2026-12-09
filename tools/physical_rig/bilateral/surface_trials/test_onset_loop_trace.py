import unittest
from onset_loop_trace import SourceLoopTrace


class Clock:
    def __init__(self): self.t = 1000000000
    def __call__(self): self.t += 10; return self.t


class SourceTraceTest(unittest.TestCase):
    def test_fixed_storage_and_original_results(self):
        trace = SourceLoopTrace(Clock(), Clock(), capacity=4)
        storage = trace.report()['fixed_storage_bytes']
        for i in range(3000):
            trace.loop()
            self.assertEqual(trace.invoke(1, lambda x: x+1, i), i+1)
            trace.decision(i, 1000000000+i*2000000, 1000000100+i*2000000)
        report = trace.report()
        self.assertTrue(report['valid'])
        self.assertEqual(storage, report['fixed_storage_bytes'])
        self.assertEqual(report['stages']['retained'], 4)
        self.assertEqual(report['decisions']['retained'], 2048)
        self.assertEqual(report['decisions']['rows'][0][0], 952)

    def test_failure_does_not_replace_original_exception(self):
        trace = SourceLoopTrace(Clock(), Clock())
        trace.decision(-1, 0, 0)
        self.assertFalse(trace.report()['valid'])
        error = RuntimeError('original publish failure')
        def publish(): raise error
        with self.assertRaises(RuntimeError) as caught: trace.invoke(6, publish)
        self.assertIs(caught.exception, error)
        self.assertEqual(trace.invoke(2, lambda: 42), 42)

    def test_stop_freezes_decisions_and_pending_stage(self):
        trace = SourceLoopTrace(Clock(), Clock())
        token = trace.enter(4)
        trace.decision(12, 1000000000, 1000000001)
        trace.freeze('original stop', 1.)
        before = trace.report()
        trace.leave(4, token); trace.decision(13, 1, 1); trace.loop()
        self.assertEqual(trace.report(), before)
        self.assertIn('witness_policy', before['unfinished_at_freeze'])

    def test_late_decision_freezes_only_recording(self):
        trace = SourceLoopTrace(Clock(), Clock())
        trace.invoke(8, lambda: None)
        trace.decision(12, 1000000000, 1000500001)
        before = trace.report()
        self.assertTrue(before['frozen'])
        self.assertEqual(trace.invoke(6, lambda: 'original publication'), 'original publication')
        self.assertEqual(trace.report(), before)


if __name__ == '__main__': unittest.main()
