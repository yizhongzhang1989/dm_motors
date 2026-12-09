import io
import json
import unittest
from contact_deferred_event_journal import DeferredEventJournal


class GuardedSink(io.StringIO):
    permitted = False
    writes = 0

    def write(self, text):
        if not self.permitted:
            raise AssertionError('Blocking sink touched during active append')
        self.writes += 1
        return super().write(text)


class JournalTests(unittest.TestCase):
    def make(self, **kw):
        sinks = GuardedSink(), GuardedSink()
        return DeferredEventJournal(*sinks, **kw), sinks

    def flush(self, journal, sinks):
        for sink in sinks:
            sink.permitted = True
        return journal.flush_after_cleanup(control_loop_finished=True,
            stop_attempts_complete=True, physical_off=True, children_reaped=True)

    def test_no_sink_io_during_active_append_and_exact_serialization(self):
        journal, sinks = self.make()
        rows = [dict(type='MONITOR_PING', time=i*.05, sequence=i) for i in range(900)]
        for row in rows:
            journal.append(row)
        self.assertEqual([s.writes for s in sinks], [0, 0])
        self.assertTrue(self.flush(journal, sinks)['qualified'])
        expected = ''.join(json.dumps(r, allow_nan=False)+'\n' for r in rows)
        self.assertTrue(all(s.getvalue() == expected for s in sinks))

    def test_fields_are_snapshotted_at_event_time(self):
        journal, sinks = self.make()
        row = dict(type='C_RELEASE', time=1., witness={'sequence': 7})
        journal.append(row)
        row['witness']['sequence'] = 999
        self.flush(journal, sinks)
        self.assertEqual(json.loads(sinks[0].getvalue())['witness']['sequence'], 7)

    def test_active_loop_or_incomplete_stop_attempts_reject_flush(self):
        for ended, attempted in [(False, True), (True, False), (1, True), (True, 1)]:
            journal, sinks = self.make()
            journal.append(dict(type='PING', time=1.))
            with self.assertRaisesRegex(RuntimeError, 'finished loop'):
                journal.flush_after_cleanup(control_loop_finished=ended,
                    stop_attempts_complete=attempted, physical_off=True, children_reaped=True)
            self.assertFalse(journal.flush_started)
            self.assertEqual([s.writes for s in sinks], [0, 0])

    def test_failed_closure_preserves_diagnostics_without_qualification(self):
        for off, reaped in [(False, True), (True, False), (False, False)]:
            journal, sinks = self.make()
            journal.append(dict(type='TERMINAL_FAILURE', time=1.))
            for sink in sinks:
                sink.permitted = True
            report = journal.flush_after_cleanup(control_loop_finished=True,
                stop_attempts_complete=True, physical_off=off, children_reaped=reaped)
            self.assertTrue(report['flushed'])
            self.assertFalse(report['qualified'])
            self.assertEqual(json.loads(sinks[0].getvalue())['type'], 'TERMINAL_FAILURE')

    def test_capacity_failure_latches_and_later_stop_logging_does_not_raise(self):
        for kw in [dict(max_events=1), dict(max_bytes=50)]:
            journal, sinks = self.make(**kw)
            journal.append(dict(type='PING', time=1.))
            with self.assertRaisesRegex(RuntimeError, 'capacity'):
                journal.append(dict(type='PING', time=2.))
            journal.append(dict(type='MONITOR_ABORT', time=3.))
            report = self.flush(journal, sinks)
            self.assertFalse(report['qualified'])
            self.assertEqual(report['suppressed_after_overflow'], 1)
            lines = sinks[0].getvalue().splitlines()
            self.assertEqual(len(lines), 2)
            self.assertEqual(json.loads(lines[-1])['type'], 'EVENT_JOURNAL_OVERFLOW')

    def test_nan_rejected_without_sink_io(self):
        journal, sinks = self.make()
        with self.assertRaises(ValueError):
            journal.append(dict(type='PING', time=float('nan')))
        self.assertEqual(journal.bytes, 0)
        self.assertEqual([s.writes for s in sinks], [0, 0])

    def test_sink_error_cannot_qualify_or_retry(self):
        journal, sinks = self.make()
        journal.append(dict(type='PING', time=1.))
        with self.assertRaises(AssertionError):
            journal.flush_after_cleanup(control_loop_finished=True,
                stop_attempts_complete=True, physical_off=True, children_reaped=True)
        self.assertFalse(journal.report()['qualified'])
        with self.assertRaisesRegex(RuntimeError, 'only once'):
            journal.flush_after_cleanup(control_loop_finished=True,
                stop_attempts_complete=True, physical_off=True, children_reaped=True)
        with self.assertRaisesRegex(RuntimeError, 'finalizing'):
            journal.append(dict(type='PING', time=2.))


if __name__ == '__main__':
    unittest.main()
