import tempfile
import unittest
from pathlib import Path
from task_layout_preflight import check


class TaskLayoutPreflightTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.task = self.root / 'task'
        self.task.mkdir()
        self.output = self.task / 'workflow'
        self.output.mkdir()
        self.runner = self.root / 'run_segment.py'
        self.recovery = self.root / 'run_recovery1259.py'
        self.recovery.write_text('pass\n')
        (self.task / 'execute_once.py').write_text('pass\n')
        self.runner.write_text("command=['python3',str(D/'execute_once.py')]\n"
                               "command=['python3',str(Q/'run_recovery1259.py')]\n")
        source = self.root / 'source'
        source.write_text('#!/bin/false\n')
        source.chmod(0o700)
        plan = self.root / 'plan.csv'
        plan.write_text('fixture only\n')
        self.config = dict(output=str(self.output), source_binary=str(source), plan=str(plan))

    def run_check(self):
        return check(self.config, self.task, self.runner, self.recovery)

    def test_prepared_layout(self):
        self.assertTrue(self.run_check()['passed'])

    def test_missing_workflow_reproduces_B578(self):
        self.output.rmdir()
        with self.assertRaisesRegex(ValueError, 'workflow directory'):
            self.run_check()

    def test_old_recovery_name_reproduces_B578(self):
        self.runner.write_text(self.runner.read_text().replace('1259', '1239'))
        with self.assertRaisesRegex(ValueError, 'Unexpected launcher script'):
            self.run_check()

    def test_missing_recovery(self):
        self.recovery.unlink()
        with self.assertRaisesRegex(ValueError, 'Missing launcher script'):
            self.run_check()

    def test_consumed_output_is_rejected(self):
        (self.output / 'owner').mkdir()
        with self.assertRaisesRegex(ValueError, 'already consumed'):
            self.run_check()

    def test_unparseable_recovery_is_rejected(self):
        self.recovery.write_text('def broken(\n')
        with self.assertRaises(SyntaxError):
            self.run_check()

    def test_duplicate_recovery_is_rejected(self):
        with self.runner.open('a') as stream:
            stream.write("duplicate=str(Q/'run_recovery1259.py')\n")
        with self.assertRaisesRegex(ValueError, 'Exactly one'):
            self.run_check()


if __name__ == '__main__':
    unittest.main()
