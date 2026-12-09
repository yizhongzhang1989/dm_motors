"""Pure supervisor contract tests: no ROS initialization or hardware imports."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

HERE = Path(__file__).parent
spec = importlib.util.spec_from_file_location('spatial_supervisor', HERE / 'run_spatial_pilot.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class SupervisorTests(unittest.TestCase):
    def test_motion_limits_are_strict_and_finite(self):
        self.assertIsNone(module.motion_problem(-327.18, -.3))
        self.assertIsNone(module.motion_problem(-338.99, -.8))
        self.assertEqual(module.motion_problem(-339., -.3), 'B_continuous_position_limit')
        self.assertEqual(module.motion_problem(339., -.3), 'B_continuous_position_limit')
        self.assertEqual(module.motion_problem(-327., -.80001), 'B_reported_speed_limit')
        self.assertEqual(module.motion_problem(float('nan'), -.3), 'nonfinite_B_motion')
        self.assertEqual(module.motion_problem(-327., float('inf')), 'nonfinite_B_motion')

    def test_motion_latch_survives_recovery_and_cleanup_can_pump(self):
        rig = module.Rig.__new__(module.Rig)
        rig.states, rig.received, rig.children = {}, {}, []
        rig.motion_guard_active, rig.motion_breach = True, None
        rig.node = None
        rig.rclpy = SimpleNamespace(spin_once=lambda *a, **k: None)
        bad = SimpleNamespace(position=-339., velocity=-.3, feedback_receive_time=99.)
        module.Rig.receive(rig, 2, bad)
        module.Rig.receive(rig, 2, SimpleNamespace(position=-327., velocity=0., feedback_receive_time=100.))
        self.assertEqual(rig.motion_breach['position'], -339.)
        with self.assertRaises(RuntimeError):
            module.Rig.pump(rig)
        rig.motion_guard_active = False
        module.Rig.pump(rig)
        self.assertIsNotNone(rig.motion_breach)

    def test_observed_takeover_preserved(self):
        self.assertFalse(module.cleanup_stop_allowed('foreign', 'mine'))
        self.assertFalse(module.cleanup_stop_allowed(None, 'mine'))

    def test_own_or_empty_cleanup(self):
        self.assertTrue(module.cleanup_stop_allowed('mine', 'mine'))
        self.assertTrue(module.cleanup_stop_allowed('', 'mine'))

    def test_fault_cleanup_requires_fresh_disabled_feedback(self):
        class Request:
            DISABLE = 3
            def __init__(self, operation):
                self.operation = operation
        for source, fresh, feedback_rx, call_error, expected_call, expected_stop in [
                ('mine', True, 101., False, True, True),
                ('', True, 101., False, True, True),
                ('foreign', True, 101., False, False, False),
                ('mine', False, 101., False, True, False),
                ('mine', True, 99., False, True, False),
                ('mine', True, 101., True, True, False)]:
            state = SimpleNamespace(active_source=source, phase=2, status=1,
                                    feedback_receive_time=feedback_rx)
            calls = []
            def call(axis, endpoint, request):
                calls.append((axis, endpoint, request.operation))
                if call_error:
                    raise TimeoutError('Lost STOP reply')
                state.phase = state.status = 0
                state.active_source = ''
            def wait(predicate, timeout):
                if not predicate():
                    raise TimeoutError('No fresh STOP observation')
            rig = SimpleNamespace(states={2: state}, received={2: 99.}, source='mine',
                topics={2: SimpleNamespace(sequence=1)}, call=call, wait=wait, fresh=lambda: fresh)
            with patch.object(module.time, 'monotonic', return_value=100.):
                result = module.fault_stop_axis(rig, 2, Request)
            self.assertEqual(bool(calls), expected_call)
            self.assertEqual(result['fresh_disabled_verified'], expected_stop)
            self.assertFalse(result['atomic_ownership_guaranteed'])

    def test_config_plan_and_mode_bound_before_ros(self):
        import hashlib
        with tempfile.TemporaryDirectory() as directory:
            d = Path(directory)
            plan = d / 'plan.csv'
            plan.write_text('time,axis,position,velocity,kp,kd,torque\n0,2,0,0,0,1.305,0\n15.1,2,0,0,0,0,0\n')
            config = d / 'config.json'
            config.write_text(json.dumps({'base_plan': {'sha256': hashlib.sha256(plan.read_bytes()).hexdigest()}}))
            sha = hashlib.sha256(config.read_bytes()).hexdigest()
            with patch.object(module.subprocess, 'check_output', return_value=json.dumps({'config_sha256': sha}).encode()):
                module.verify_inputs(plan, d / 'binary', config, sha, 'shadow')
                module.verify_inputs(plan, d / 'binary', config, sha, 'apply')
                with self.assertRaises(ValueError):
                    module.verify_inputs(plan, d / 'binary', config, '0' * 64, 'shadow')
                with self.assertRaises(ValueError):
                    module.verify_inputs(plan, d / 'binary', config, sha, 'automatic')
                plan.write_text(plan.read_text().replace('1.305', '1.300'))
                with self.assertRaises(ValueError):
                    module.verify_inputs(plan, d / 'binary', config, sha, 'apply')


if __name__ == '__main__':
    unittest.main()
