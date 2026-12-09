import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import unittest

from exact_process_close import close_exact_process


class ExactCloseTests(unittest.TestCase):
    def child(self, handler='raise SystemExit(0)'):
        code = ("import signal,time\n"
                "def stop(*args):\n " + handler + "\n"
                "signal.signal(signal.SIGINT, stop)\n"
                "print('READY',flush=True)\n"
                "while True: time.sleep(.01)\n")
        process = subprocess.Popen([sys.executable, '-u', '-c', code],
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.addCleanup(self.reap, process)
        self.assertTrue(select.select([process.stdout], [], [], 2.)[0])
        self.assertEqual(process.stdout.readline(), b'READY\n')
        p = Path('/proc', str(process.pid))
        identity = dict(pid=process.pid, start_ticks=p.joinpath('stat').read_text().rsplit(')', 1)[1].split()[19],
                        args=p.joinpath('cmdline').read_bytes())
        return process, identity

    @staticmethod
    def reap(process):
        if process.poll() is None:
            process.kill()
        process.wait(timeout=2.)
        process.stdout.close()
        process.stderr.close()

    @staticmethod
    def verify(identity):
        p = Path('/proc', str(identity['pid']))
        if (p.joinpath('stat').read_text().rsplit(')', 1)[1].split()[19] != identity['start_ticks']
                or p.joinpath('cmdline').read_bytes() != identity['args']):
            raise ValueError('Live process identity changed')

    def test_exact_live_process_stops_and_reaps(self):
        process, identity = self.child()
        result = close_exact_process(identity, self.verify)
        self.assertTrue(result['requested'] and result['pidfd_exit_observed'])
        self.assertEqual(process.wait(timeout=1.), 0)

    def test_identity_change_never_signals_child(self):
        process, identity = self.child()
        identity['start_ticks'] = 'wrong'
        with self.assertRaises(ValueError):
            close_exact_process(identity, self.verify)
        self.assertIsNone(process.poll())

    def test_delayed_exit_needs_no_post_signal_identity_read(self):
        process, identity = self.child('time.sleep(.035); raise SystemExit(0)')
        calls = []
        def verify_once(value):
            calls.append(value)
            if len(calls) != 1:
                raise ValueError('Live process identity changed')
            self.verify(value)
        result = close_exact_process(identity, verify_once)
        self.assertTrue(result['exit_observed'])
        self.assertEqual(len(calls), 1)
        self.assertEqual(process.wait(timeout=1.), 0)

    def test_exit_between_verification_and_signal(self):
        process, identity = self.child()
        def exit_after_verify(value):
            self.verify(value)
            process.terminate()
            process.wait(timeout=1.)
        result = close_exact_process(identity, exit_after_verify)
        self.assertTrue(result['exit_observed'] and result['exited_after_verification'])
        self.assertFalse(result['requested'])

    def test_timeout_remains_failure_without_escalation(self):
        process, identity = self.child('return')
        result = close_exact_process(identity, self.verify, timeout=.03)
        self.assertTrue(result['requested'])
        self.assertFalse(result['exit_observed'])
        self.assertIsNone(process.poll())

    def test_already_exited_requires_no_signal(self):
        process, identity = self.child()
        process.terminate()
        process.wait(timeout=1.)
        result = close_exact_process(identity, lambda _: self.fail('No live verification needed'))
        self.assertTrue(result['exit_observed'] and result['already_absent'])
        self.assertFalse(result['requested'])


if __name__ == '__main__':
    unittest.main()
