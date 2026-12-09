"""Frozen parent/tick/chronology regression, with deterministic observation clocks.

Usage: python test_monitor_parent_observation_clock.py frozen_monitor.py
Real ReleaseBinding, MovingUnloadedProof and FinalSampleChronology methods run
without ROS. Plant/startup state is a fixture; this does not qualify hardware.
"""
import ast
import copy
from collections import deque
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

from monitor_parent_observation_clock import install


def definitions(source, names, scope):
    tree = ast.parse(source)
    for name in names:
        nodes = [n for n in ast.walk(tree)
                 if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name == name]
        if len(nodes) != 1:
            raise ValueError('Unique frozen definition required: '+name)
        exec(compile(ast.fix_missing_locations(ast.Module(body=nodes, type_ignores=[])),
                     '<frozen '+name+'>', 'exec'), scope)


def fixture(source, *, rows_pending=True, delay=.00004, incomplete=False):
    from test_unloaded_moving_release import selected
    from unloaded_moving_release import ReleaseBinding, finite
    from moving_unloaded_c_proof import derive

    packets, event = selected(.0005)
    stamp = event['host_time']
    clock = [stamp+.0019]

    def monotonic():
        clock[0] += delay
        return clock[0]

    class Base:
        def __init__(self, *args, **kwargs):
            self.failure = None
            self.sources = {1: 'AB', 3: 'C'}
            self.plan_started = 100.
            self.fd_fence = self.fd_wire = None
            self.neutral_first = self.neutral_request = self.neutral_reply = None
            self.arm_fence = None
            self.native_latest = {i: {'rx_steady': int(stamp*1e9)} for i in (1, 3)}

        def fail(self, message):
            self.failure = self.failure or message

    proof = derive(NS(C26Proof=Base))(release_face='unloaded', detect_motion=False)
    proof.binding = ReleaseBinding(100.)
    for packet in packets[:-1] if incomplete else packets:
        proof.binding.witness.observe(packet, select_event=False)
    proof.binding.transition(stamp+.0008)
    scope = dict(copy=copy, math=math, deque=deque, finite=finite,
                 time=NS(monotonic=monotonic), HEARTBEAT=.2, PROCESS_MAX=46.,
                 STOP_DEADLINE=35., ACTIVE_MAX=32., STATE_AGE=.1)
    # Every nested method involved in the actual AB439 regression is unchanged.
    definitions(source, ['FinalSampleChronology', 'c_evidence', 'tick', 'parent'], scope)
    Monitor = type('FrozenMonitor', (), {k: scope[k] for k in ('parent', 'tick', 'c_evidence')})
    m = Monitor()
    m.__dict__.update(c26=proof, terminal=None, failure=None, started=100., trial_boot=100.,
                     ready=True, c_discovery_pending=None, c_discovered=True,
                     release_bound_emitted=False, c_prepared_emitted=True,
                     active_since=100., armed_at=100., begin_at=100., ping=stamp,
                     sequence=0, arm_rejection=None, c_release_announced=None)
    m.final_samples = scope['FinalSampleChronology']({})
    if rows_pending:
        # Pending rows cause actual resolve()->awaiting_release_binding()->tick().
        # Their contents are not consulted until the endpoint is bound.
        m.final_samples.rows = [dict(sample={}, callback=stamp+.0012, evidence=None)]
    m.c_release = lambda: None
    m.fresh_all = lambda now: True
    m.event = lambda *args, **kwargs: None

    def stop(reason, now, **kwargs):
        if m.terminal is None:
            m.terminal, m.failure = now, reason
    m.stop = stop
    message = dict(type='C_RELEASE', seq=1, sent_time=stamp+.001,
                   phase_sent=stamp, metadata=copy.deepcopy(event))
    return m, message, clock, scope


class ParentClockTests(unittest.TestCase):
    def test_pending_final_sample_reproduces_original_failure(self):
        old, message, clock, _ = fixture(SOURCE)
        old.parent(message, clock[0])
        self.assertIn('Invalid moving release binding clock', old.failure)
        self.assertIsNone(old.c26.binding.proposal)

    def test_current_clock_binds_after_nested_chronology_work(self):
        m, message, clock, _ = fixture(install(SOURCE))
        incoming = clock[0]
        m.parent(message, incoming)
        self.assertIsNone(m.failure)
        self.assertTrue(m.c26.binding.verified['motion_witness'])
        self.assertGreater(m.c26.binding.proposal_arrival, incoming)
        self.assertEqual(m.c26.binding.last_clock, clock[0])
        self.assertIsNone(m.c26.withdrawal_confirmed)  # No invented raw zero/ACK.

    def test_normal_case_without_pending_rows(self):
        for source in (SOURCE, install(SOURCE)):
            m, message, clock, _ = fixture(source, rows_pending=False)
            m.parent(message, clock[0])
            self.assertIsNone(m.failure)
            self.assertIsNotNone(m.c26.binding.verified)

    def test_work_crossing_original_four_ms_is_not_backdated(self):
        m, message, clock, _ = fixture(install(SOURCE), delay=.0011)
        m.parent(message, clock[0])
        self.assertIsNotNone(m.failure)
        self.assertIsNone(m.c26.binding.verified)

    def test_missing_independent_packet_stays_pending_then_fails(self):
        m, message, clock, _ = fixture(install(SOURCE), incomplete=True)
        m.parent(message, clock[0])
        self.assertIsNone(m.failure)
        self.assertIsNone(m.c26.binding.verified)
        # The unchanged binding still rejects missing evidence at event+4ms.
        with self.assertRaises(ValueError):
            m.c26.binding.tick(message['phase_sent']+.0041)

    def test_stale_message_is_rechecked_after_nested_work(self):
        m, message, clock, _ = fixture(install(SOURCE))
        message['sent_time'] = clock[0]-.19999
        m.parent(message, clock[0])
        self.assertIn('Malformed/stale/nonmonotonic', m.failure)
        self.assertIsNone(m.c26.binding.proposal)

    def test_existing_terminal_state_cannot_be_resurrected(self):
        m, message, clock, _ = fixture(install(SOURCE))
        m.stop('prior failure', clock[0])
        m.parent(message, clock[0])
        self.assertEqual(m.failure, 'prior failure')
        self.assertIsNone(m.c26.binding.proposal)

    def test_genuine_regression_is_still_rejected(self):
        m, message, clock, _ = fixture(install(SOURCE))
        m.c26.binding.tick(clock[0]+.0001)
        m.parent(message, clock[0])
        self.assertIsNotNone(m.terminal)
        self.assertEqual(m.c26.binding.failure, 'Invalid moving release binding clock')

    def test_each_decoded_fifo_message_gets_current_time(self):
        def run(source):
            tree = ast.parse(source)
            loops = [n for n in ast.walk(tree) if isinstance(n, ast.While)
                     and "b'\\n' in buffer" in ast.unparse(n.test)]
            self.assertEqual(len(loops), 2)
            for loop in loops:
                clocks, observed = [1.], []
                def decode(line):
                    clocks[0] += .0001
                    return json.loads(line)
                def parent(message, now):
                    observed.append((message, now, clocks[0]))
                    clocks[0] += .0005
                scope = dict(buffer=b'{"seq":1}\n{"seq":2}\n', now=1.,
                             monitor=NS(terminal=None, parent=parent),
                             time=NS(monotonic=lambda: clocks[0]), json=NS(loads=decode))
                exec(compile(ast.Module(body=[loop], type_ignores=[]), '<FIFO>', 'exec'), scope)
                yield observed
        for observed in run(SOURCE):
            self.assertTrue(any(now < actual for _, now, actual in observed))
        for observed in run(install(SOURCE)):
            self.assertEqual([m['seq'] for m, _, _ in observed], [1, 2])
            self.assertTrue(all(now == actual for _, now, actual in observed))

    def test_unknown_or_already_modified_layout_rejected(self):
        for source in ('', install(SOURCE)):
            with self.assertRaises(ValueError):
                install(source)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    path = Path(sys.argv[1])
    SOURCE = path.read_text()
    sys.path.insert(0, str(path.parent.parent))
    unittest.main(argv=[sys.argv[0]])
