"""Exercise the actual frozen monitor loop with deterministic queued work.

Pass its source path as the sole command-line argument. No ROS or hardware is
opened. Synthetic service durations demonstrate scheduling and fail-closed
behavior; they are not predictions of real-time latency.
"""
import ast
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

from monitor_parent_priority import prioritize_parent_controls


def loop_body(source):
    loops = [n for n in ast.walk(ast.parse(source)) if isinstance(n, ast.While)
             and any(isinstance(x, ast.Expr) and ast.unparse(x.value) ==
                     'runtime_trace.loop()' for x in n.body)]
    if len(loops) != 1:
        raise ValueError('Exact monitor loop required')
    body = next(n.body for n in loops[0].body if isinstance(n, ast.Try))
    return compile(ast.fix_missing_locations(ast.Module(body=body, type_ignores=[])),
                   '<actual monitor iteration>', 'exec')


def simulate(source, *, eof=False, late_reply=False, signal=None):
    clock = [0.]
    event = .0002
    calls = []
    monitor = NS(terminal=None, passive_io_ready=True)
    proof = NS(binding=NS(event_time=None), withdrawal_confirmed=None,
               failure=None, plan_started=0., plan_end=26.,
               native_latest={1: {'rx_steady': 0}, 3: {'rx_steady': 0}})
    monitor.c26 = proof
    got = dict(reply=None, zero=None, parent=False)

    def stop(reason, now):
        monitor.terminal = now
        proof.failure = reason

    def parent(row, now):
        calls.append(('parent', now))
        assert row == {'type': 'C_RELEASE'}
        got['parent'] = True
        proof.binding.event_time = event

    monitor.parent = parent
    monitor.parent_eof = lambda now: stop('EOF', now)
    monitor.interrupted = lambda sig, now: stop('signal', now)
    monitor.stop = stop
    monitor.c_release = lambda: proof.withdrawal_confirmed
    monitor.event = lambda *args, **kwargs: None

    def tick(now):
        if monitor.terminal is None and got['parent'] and proof.withdrawal_confirmed is None:
            if now > event + .004:
                stop('original confirmation deadline', now)
    monitor.tick = tick

    read = [False]
    def os_read(fd, size):
        assert fd == 99 and size == 65536
        if eof:
            return b''
        if not read[0] and clock[0] >= event:
            read[0] = True
            return b'{"type":"C_RELEASE"}\n'
        raise BlockingIOError

    source_calls = [0]
    def invoke(tag, function, *args, **kwargs):
        if tag == 9:
            return function(*args, **kwargs)
        duration = {1: .00005, 2: .001, 3: .0001, 4: .0001,
                    5: .0003, 6: .0004, 7: .0015, 8: .001}[tag]
        if tag == 2:
            source_calls[0] += 1
            if source_calls[0] > 1:
                duration = .0002
        clock[0] += duration
        calls.append((tag, clock[0]))
        if tag == 1 and clock[0] >= event + (.005 if late_reply else .0004):
            got['reply'] = clock[0]
        if tag == 4 and clock[0] >= event + .001 and got['zero'] is None:
            got['zero'] = clock[0]
        if tag == 4 and got['parent'] and got['reply'] is not None and got['zero'] is not None:
            if max(got['reply'], got['zero'], clock[0]) <= event + .004:
                proof.withdrawal_confirmed = clock[0]
            else:
                stop('original confirmation deadline', clock[0])

    noop = lambda *args, **kwargs: None
    ns = dict(time=NS(monotonic=lambda: clock[0]), monitor=monitor,
              pending_signal=[signal], runtime_trace=NS(invoke=invoke),
              raw_rx=NS(drain=noop), raw_tx=NS(drain=noop), dispatch_wire_tx=noop,
              bounded_callbacks=noop, native_executor=NS(spin_once=noop),
              last_native_pump=-1., rclpy=NS(ok=lambda: True), buffer=b'',
              os=NS(read=os_read), sys=NS(stdin=NS(fileno=lambda: 99)), json=json,
              loop_pacer=NS(finish=noop), passive_observers_ready=lambda *args: True)
    monitor.rx = noop
    for prefix in ('critical', 'source', 'c_feedback', 'ab_feedback'):
        ns[prefix + '_executor'] = NS()
        ns[prefix + '_count'] = [0]
    ns['executor'] = NS()
    ns['main_count'] = [0]
    exec(loop_body(source), ns)
    return monitor, calls


class PriorityTests(unittest.TestCase):
    def test_waiting_release_evidence_precedes_ordinary_work(self):
        old, _ = simulate(SOURCE)
        new, calls = simulate(prioritize_parent_controls(SOURCE))
        self.assertIsNotNone(old.terminal)
        self.assertIsNone(new.terminal)
        self.assertLessEqual(new.c26.withdrawal_confirmed, .0042)
        self.assertLess(next(i for i, c in enumerate(calls) if c[0] == 'parent'),
                        next(i for i, c in enumerate(calls) if c[0] == 7))

    def test_late_evidence_still_fails(self):
        for source in (SOURCE, prioritize_parent_controls(SOURCE)):
            monitor, _ = simulate(source, late_reply=True)
            self.assertIsNotNone(monitor.terminal)
            self.assertIsNone(monitor.c26.withdrawal_confirmed)

    def test_eof_and_signal_stop_before_ordinary_work(self):
        for kwargs in (dict(eof=True), dict(signal=15)):
            monitor, calls = simulate(prioritize_parent_controls(SOURCE), **kwargs)
            self.assertIsNotNone(monitor.terminal)
            self.assertFalse(any(c[0] in (7, 8) for c in calls))

    def test_unknown_or_already_changed_source_rejected(self):
        for source in ('', prioritize_parent_controls(SOURCE)):
            with self.assertRaises(ValueError):
                prioritize_parent_controls(source)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit('usage: test_monitor_parent_priority.py frozen_monitor.py')
    SOURCE = Path(sys.argv[1]).read_text()
    unittest.main(argv=[sys.argv[0]])
