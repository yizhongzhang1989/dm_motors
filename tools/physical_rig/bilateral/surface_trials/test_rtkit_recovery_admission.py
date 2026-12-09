import subprocess
import types
import unittest
from unittest.mock import patch

import rtkit_recovery_admission as recovery


LIVE = dict(pid=42, active='active', substate='running')
ABSENT = dict(pid=0, active='failed', substate='failed')


class RecoveryAdmissionTests(unittest.TestCase):
    def run_gate(self, states, gate, activation=None, retired=None, ticks=None):
        retired = retired or (lambda: None)
        activation = activation or subprocess.CompletedProcess([], 0, 'u 1\n', '')
        with patch.object(recovery, 'service_state', side_effect=states), \
             patch.object(recovery.subprocess, 'run', return_value=activation) as call, \
             patch.object(recovery.time, 'monotonic', side_effect=ticks or [100.] * 30):
            value = recovery.wait_recovery_quiet(
                types.SimpleNamespace(wait_quiet=gate), lambda: None, 120., retired)
            return value, call.call_count

    def test_live_service_uses_original_gate_and_limits_without_activation(self):
        seen = []
        def gate(pump, deadline, threads, processes):
            seen.append((deadline, threads, processes))
            return dict(passed=True)
        result, calls = self.run_gate([LIVE], gate)
        self.assertEqual(calls, 0)
        self.assertEqual(seen, [(120., 10, 3)])
        self.assertTrue(result['passed'])

    def test_missing_service_activates_once_without_resetting_deadline(self):
        seen = []
        def gate(pump, deadline, threads, processes):
            seen.append(deadline)
            return dict(passed=True)
        result, calls = self.run_gate([ABSENT], gate, ticks=[100., 100., 101., 101., 104.])
        self.assertEqual(calls, 1)
        self.assertEqual(seen, [120.])
        self.assertEqual(len(result['recovery_service_activations']), 1)

    def test_death_between_state_and_original_proc_read(self):
        seen = []
        def gate(pump, deadline, threads, processes):
            seen.append(deadline)
            if len(seen) == 1:
                raise FileNotFoundError(2, 'missing daemon', '/proc/0/cmdline')
            return dict(passed=True)
        result, calls = self.run_gate([LIVE, ABSENT, ABSENT], gate)
        self.assertEqual(calls, 1)
        self.assertEqual(seen, [120., 120.])
        self.assertTrue(result['passed'])

    def test_failed_activation_stops(self):
        with self.assertRaisesRegex(RuntimeError, 'activation failed'):
            self.run_gate([ABSENT], lambda *args: self.fail('gate ran'),
                          subprocess.CompletedProcess([], 1, '', 'denied'))

    def test_second_disappearance_does_not_activate_again(self):
        def gate(*args):
            raise FileNotFoundError(2, 'missing daemon', '/proc/0/cmdline')
        with self.assertRaises(FileNotFoundError):
            self.run_gate([ABSENT], gate)

    def test_original_budget_rejection_is_not_retried(self):
        def gate(*args):
            raise AssertionError('Whole-user RT thread budget exceeded')
        with self.assertRaisesRegex(AssertionError, 'budget exceeded'):
            self.run_gate([LIVE], gate)

    def test_core_retirement_failure_prevents_activation(self):
        def retired():
            raise RuntimeError('core still live')
        with self.assertRaisesRegex(RuntimeError, 'core still live'):
            self.run_gate([], lambda *args: self.fail('gate ran'), retired=retired)

    def test_unrelated_missing_file_is_not_service_recovery(self):
        def gate(*args):
            raise FileNotFoundError(2, 'missing file', '/tmp/unrelated')
        with self.assertRaises(FileNotFoundError):
            self.run_gate([LIVE], gate)

    def test_modified_daemon_arguments_are_rejected(self):
        out = 'MainPID=0\nActiveState=failed\nSubState=failed\nExecStart={ argv[]=/usr/libexec/rtkit-daemon --threads-per-user-max=99 ; }\n'
        with patch.object(recovery.subprocess, 'run', return_value=subprocess.CompletedProcess([], 0, out, '')):
            with self.assertRaisesRegex(RuntimeError, 'configuration differs'):
                recovery.service_state()


if __name__ == '__main__':
    unittest.main()
