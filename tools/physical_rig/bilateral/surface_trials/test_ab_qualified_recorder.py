"""Three inherited AB binding checks only; exact recorder main qualification pending.

These tests cover source binding only. The new recorder main and parent
startup still require private ROS qualification before any hardware admission.
"""
import copy
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch


PATH = Path(__file__).with_name('ab_qualified_recorder.py')
SOURCE_SHA = '9e082f6175b7cbc3d7d427922c4b498059990d6822380ee44cb890800c558fb4'
assert hashlib.sha256(PATH.read_bytes()).hexdigest() == SOURCE_SHA
SPEC = importlib.util.spec_from_file_location('ordinary_readonly_recorder_under_test', PATH)
R = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(R)
FQN = '/research_ordinary_k20_001/bilateral_control'  # Pure-test example; no deployment selection.
SOURCE = 'bilateral_private_ordinary_recorder_001'
C_SOURCE = 'c_only_private_ordinary_recorder_001'


class RecorderContractTests(unittest.TestCase):
    def test_01_explicit_distinct_controller_and_two_callback_barriers(self):
        bindings = R.controller_bindings(FQN, SOURCE)
        self.assertEqual(bindings, [
            dict(topic=FQN + '/state', source=SOURCE, role='research'),
            dict(topic='/bilateral_control/state', source='bilateral_b38c17e24969a0fc', role='original')])
        for namespace, source in ((FQN + '/', SOURCE), ('research_t7_001/bilateral_control', SOURCE),
                ('//research_t7_001/bilateral_control', SOURCE), ('/bilateral_control', SOURCE),
                (FQN, R.LEGACY_SOURCE), (FQN, 'short'), (FQN, True)):
            with self.subTest(namespace=namespace, source=source), self.assertRaises(ValueError):
                R.controller_bindings(namespace, source)
        readiness = R.ControllerReadiness(bindings)
        readiness.observe(dict(topic=FQN + '/state', controller_source=SOURCE, host_time=1.))
        self.assertFalse(readiness.ready())
        readiness.observe(dict(topic='/unselected/state', controller_source=R.LEGACY_SOURCE, host_time=1.))
        for bad in (float('nan'), True, 0.):
            readiness.observe(dict(topic='/bilateral_control/state', controller_source=R.LEGACY_SOURCE,
                                   host_time=bad))
        self.assertFalse(readiness.ready())
        readiness.observe(dict(topic='/bilateral_control/state', controller_source=R.LEGACY_SOURCE, host_time=2.))
        self.assertTrue(readiness.ready())
        readiness.observe(dict(topic=FQN + '/state', controller_source=SOURCE, host_time=3.))
        self.assertEqual(readiness.first[FQN + '/state']['host_time'], 1.)
        self.assertEqual(readiness.quality(), [])
        bindings[0]['source'] = 'mutated_caller_controller_source'
        self.assertEqual(readiness.bindings, R.controller_bindings(FQN, SOURCE))
        self.assertEqual(R.target_bindings(SOURCE, C_SOURCE),
                         [dict(source=SOURCE, axes=[1, 2]), dict(source=C_SOURCE, axes=[3])])
        for ab, c in ((SOURCE, SOURCE), (SOURCE, R.LEGACY_SOURCE), (R.LEGACY_SOURCE, C_SOURCE),
                      (SOURCE, ''), (SOURCE, True), (SOURCE, 'short')):
            with self.subTest(ab=ab, c=c), self.assertRaises(ValueError):
                R.target_bindings(ab, c)

    def test_02_crossed_source_and_later_source_change_remain_quality_failures(self):
        readiness = R.ControllerReadiness(R.controller_bindings(FQN, SOURCE))
        readiness.observe(dict(topic=FQN + '/state', controller_source=R.LEGACY_SOURCE, host_time=1.))
        readiness.observe(dict(topic='/bilateral_control/state', controller_source=SOURCE, host_time=1.))
        self.assertFalse(readiness.ready())
        for binding in readiness.bindings:
            readiness.observe(dict(topic=binding['topic'], controller_source=binding['source'], host_time=2.))
        self.assertTrue(readiness.ready())
        self.assertEqual(len(readiness.quality()), 2)
        first = copy.deepcopy(readiness.first)
        readiness.observe(dict(topic=FQN + '/state', controller_source='bilateral_restarted_private_001', host_time=3.))
        self.assertEqual(readiness.first, first)
        self.assertIn('bilateral_restarted_private_001', readiness.unexpected[FQN + '/state'])

    def test_03_independent_ab_c_barriers_reject_crossed_sources_and_copy_maps(self):
        bindings = R.target_bindings(SOURCE, C_SOURCE)
        ready = R.JointTargetReadiness(bindings)
        bindings[0]['axes'].append(3)
        bindings[1]['source'] = SOURCE
        self.assertEqual(ready.bindings, R.target_bindings(SOURCE, C_SOURCE))
        def target(axis, **changes):
            suffix = 'target' if axis == 3 else 'setpoint'
            row = dict(axis=axis, client_id=C_SOURCE if axis == 3 else SOURCE,
                       topic=f'/motor_{axis}/{suffix}', sequence=7, host_time=1.)
            row.update(changes)
            return row
        for row in (target(3, client_id=SOURCE), target(3, topic='/motor_3/setpoint'),
                    target(3, client_id=R.LEGACY_SOURCE), target(3, sequence=0)):
            ready.observe(row)
        self.assertEqual(ready.drain_ready(), [])
        ready.observe(target(3, sequence=5))
        c_event = ready.drain_ready()
        self.assertEqual(c_event, [dict(type='C_TARGETS_READY', source=C_SOURCE, axes=[3],
            first_sequences={'3': 5}, first_host_times={'3': 1.})])
        c_event[0]['axes'].append(1)
        ready.observe(target(1))
        for row in (target(2, client_id=R.LEGACY_SOURCE), target(2, client_id=C_SOURCE),
                    target(2, topic='/motor_2/target'), target(2, sequence=True), target(2, sequence=0),
                    target(2, host_time=float('nan'))):
            ready.observe(row)
        self.assertEqual(ready.drain_ready(), [])
        self.assertTrue(ready.quality())  # Later correct callbacks never erase crossed-source evidence.
        snapshot = ready.snapshot()
        snapshot[0]['source'] = C_SOURCE
        snapshot[1]['axes'].append(1)
        self.assertEqual(ready.snapshot(), R.target_bindings(SOURCE, C_SOURCE))
        ready.observe(target(2, sequence=9, host_time=2.))
        self.assertEqual(ready.drain_ready(), [dict(type='TARGETS_READY', source=SOURCE, axes=[1, 2],
            first_sequences={'1': 7, '2': 9}, first_host_times={'1': 1., '2': 2.})])
        self.assertEqual(ready.drain_ready(), [])
        self.assertTrue(ready.quality())



if __name__ == '__main__':
    unittest.main()
