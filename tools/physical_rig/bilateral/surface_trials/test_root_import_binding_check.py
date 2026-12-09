import tempfile
import unittest
from pathlib import Path

from root_import_binding_check import check


class ImportBindingTests(unittest.TestCase):
    def run_check(self, source):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'runner.py'
            path.write_text(source)
            return check(path)

    def test_used_module_then_environment_rebinding(self):
        with self.assertRaisesRegex(ValueError, "'H'"):
            self.run_check('import wave as H\nentry=H.entry\nH=environment()\nface=H.FACE\n')

    def test_distinct_waveform_and_environment_names(self):
        result = self.run_check('import wave as Wave\nH=environment()\nface=Wave.FACE\n')
        self.assertTrue(result['passed'])

    def test_branch_and_exception_binding(self):
        for statement in ['if flag:\n    H={}\n', 'try:\n    call()\nexcept Exception as H:\n    pass\n']:
            with self.subTest(statement=statement), self.assertRaises(ValueError):
                self.run_check('import wave as H\n' + statement)

    def test_from_import_and_duplicate_import(self):
        for source in ['from wave import entry\nentry=0\n', 'import wave as H\nimport env as H\n']:
            with self.subTest(source=source), self.assertRaises(ValueError):
                self.run_check(source)

    def test_local_names_do_not_replace_outer_module(self):
        self.assertTrue(self.run_check('import wave as H\ndef local():\n    H={}\nxs=[H for H in values]\n')['passed'])

    def test_runner_never_executed(self):
        self.assertTrue(self.run_check("raise RuntimeError('never run')\nimport unavailable_hardware\n")['passed'])


if __name__ == '__main__':
    unittest.main()
