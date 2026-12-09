"""Failure admission and liveness regressions from the real AC015 startup loss."""
import os
from post_stop_events import EventPipe
import unittest
from collections import deque
from post_stop_lifecycle import ReaderWatch
from post_stop_native import Observer, Gate, STATE_FIELDS


def event(kind, stamp, **kwargs):
    return dict(type=kind, time_ns=stamp,
                latest_rx={str(a): stamp-1_000_000 for a in (1, 2, 3)}, **kwargs)


class WatchTest(unittest.TestCase):
    def watching(self):
        w = ReaderWatch()
        w.receive(event('READY', 1_000_000), 2_000_000)
        self.assertEqual(w.begin(3_000_000), 'WATCH 3000000\n')
        w.receive(event('WATCHED', 4_000_000, sent_ns=3_000_000), 5_000_000)
        return w

    def test_ready_alone_cannot_admit_enable(self):
        w = ReaderWatch(); w.receive(event('READY', 1_000_000), 2_000_000)
        with self.assertRaises(RuntimeError): w.admit(2_000_000)

    def test_failure_after_ready_blocks_watch(self):
        w = ReaderWatch(); w.receive(event('READY', 1_000_000), 2_000_000)
        with self.assertRaisesRegex(RuntimeError, 'reader failure'):
            w.receive(dict(type='FAILURE', error='Compact silence'), 3_000_000)
        with self.assertRaises(RuntimeError): w.begin(4_000_000)

    def test_continuous_heartbeat_admits(self):
        w = self.watching()
        for seq in range(1, 7):
            stamp = 4_000_000+seq*5_000_000
            w.receive(event('HEARTBEAT', stamp, sequence=seq), stamp+100_000)
            w.check(stamp+100_000, True, False); w.admit(stamp+100_000)

    def test_suspended_live_process_rejected_at20ms(self):
        w = self.watching(); w.check(23_999_999, True, False)
        with self.assertRaisesRegex(RuntimeError, 'heartbeat20ms'): w.check(24_000_000, True, False)
        with self.assertRaises(RuntimeError): w.admit(24_000_000)

    def test_exit_eof_failure_done_are_rejected(self):
        for running, eof in ((False, False), (True, True)):
            with self.assertRaises(RuntimeError): self.watching().check(6_000_000, running, eof)
        for kind in ('FAILURE', 'DONE', 'NON_JSON'):
            with self.assertRaises(RuntimeError): self.watching().receive(event(kind, 6_000_000), 6_000_000)

    def test_stale_delivery_cannot_refresh_heartbeat(self):
        with self.assertRaisesRegex(RuntimeError, 'event20ms'):
            self.watching().receive(event('HEARTBEAT', 9_000_000, sequence=1), 29_000_000)

    def test_stale_raw_in_fresh_heartbeat_rejected(self):
        row = event('HEARTBEAT', 30_000_000, sequence=1); row['latest_rx']['3'] = 10_000_000
        with self.assertRaisesRegex(RuntimeError, 'raw freshness'):
            self.watching().receive(row, 30_000_001)

    def test_ack_and_sequence_cannot_be_replayed(self):
        w = self.watching()
        with self.assertRaises(RuntimeError): w.receive(event('WATCHED', 6_000_000, sent_ns=3_000_000), 6_000_001)
        for seq in (0, 2):
            with self.assertRaises(RuntimeError): self.watching().receive(event('HEARTBEAT', 9_000_000, sequence=seq), 9_000_001)

    def test_missing_ack_has_fixed_deadline(self):
        w = ReaderWatch(); w.receive(event('READY', 1_000_000), 2_000_000); w.begin(3_000_000)
        with self.assertRaises(RuntimeError): w.check(23_000_000, True, False)


class QualificationTest(unittest.TestCase):
    def observer(self):
        o = Observer.__new__(Observer)
        read_fd,write_fd = os.pipe()
        self.addCleanup(os.close,read_fd); self.addCleanup(os.close,write_fd)
        os.set_blocking(read_fd,False)
        o.events = EventPipe(write_fd)
        o.test_read_fd = read_fd
        o.created = 1; o.ready_ns = 100_000_000; o.watch_ns = o.watch_sent_ns = None
        o.errors = []; o.c = dict(private=True)
        state = {k: 0 for k in STATE_FIELDS}
        state.update(simulated=True, feedback_fresh=True, absolute_position_valid=True)
        o.states = {a: (299_000_000, dict(state)) for a in (1, 2, 3)}
        o.gates = {a: Gate() for a in (1, 3)}
        o.compact_history = {a: deque((t, t+100_000) for t in range(50_000_000, 300_000_000, 2_000_000)) for a in (1, 2, 3)}
        o.latest_rx = {a: 298_000_000 for a in (1, 2, 3)}
        return o

    def test_watch_requires_full_recent_history(self):
        o = self.observer()
        o.watch(299_000_000, 300_000_000)
        self.assertIn(b'WATCHED', os.read(o.test_read_fd,4096)); self.assertEqual(o.watch_ns, 300_000_000)

    def test_startup_delay_is_not_qualified_history(self):
        o = self.observer(); o.compact_history[3] = deque((t, t+21_000_000) for t, _ in o.compact_history[3])
        with self.assertRaisesRegex(AssertionError, 'delivery'): o.watch(299_000_000, 300_000_000)
        self.assertIsNone(o.watch_ns)

    def test_raw_gap_and_missing_axis_history_rejected(self):
        for missing in (True, False):
            o = self.observer()
            o.compact_history[3] = deque() if missing else deque((t, r) for t, r in o.compact_history[3] if not 200_000_000 <= t <= 220_000_000)
            with self.assertRaises(AssertionError): o.watch(299_000_000, 300_000_000)

    def test_active_axis_cannot_watch(self):
        o = self.observer(); o.states[1][1]['phase'] = 2
        with self.assertRaisesRegex(AssertionError, 'idle'): o.watch(299_000_000, 300_000_000)

    def test_failure_is_emitted_immediately_once(self):
        o = self.observer()
        o.fail('lost input'); o.fail('lost input')
        self.assertEqual(os.read(o.test_read_fd,4096).count(b'FAILURE'), 1)

    def test_idle_finish_requires_qualified_unenabled_episode(self):
        o = self.observer()
        with self.assertRaises(AssertionError): o.finish_idle(300_000_000)
        o.watch_ns = 290_000_000
        o.finish_idle(300_000_000)
        self.assertEqual(o.finish_kind, 'unenabled_startup')
        o.gates[1].fc = 291_000_000
        with self.assertRaises(AssertionError): o.finish_idle(300_000_000)

    def test_idle_finish_cannot_hide_reader_failure_or_stale_raw(self):
        o = self.observer(); o.watch_ns = 290_000_000
        o.errors = ['failure']
        with self.assertRaises(AssertionError): o.finish_idle(300_000_000)
        o.errors = []; o.latest_rx[3] = 280_000_000
        with self.assertRaises(AssertionError): o.finish_idle(300_000_000)


if __name__ == '__main__':
    unittest.main()
