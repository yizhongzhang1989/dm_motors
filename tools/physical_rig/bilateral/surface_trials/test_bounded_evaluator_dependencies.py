"""Regression for generated evaluator imports missing from the frozen package."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from build_bounded_unloaded_evaluators import freeze_dependencies


class GeneratedDependenciesTest(unittest.TestCase):
    def test_generated_entry_runs_without_repository_on_search_path(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / 'repository'
            output = Path(temporary) / 'package'
            root.mkdir()
            output.mkdir()
            # This entry is generated only after the metric modules are copied.
            entry = output / 'raw_entry.py'
            entry.write_text('from raw_guard import limit\nprint(limit())\n')
            (root / 'raw_guard.py').write_text(
                'from data_loader import load\ndef limit(): return load()["limit"]\n')
            (root / 'data_loader.py').write_text(
                'import json\nfrom pathlib import Path\n'
                'def load(): return json.loads(Path(__file__).with_name("limits.json").read_text())\n')
            (root / 'limits.json').write_text(json.dumps({'limit': .7}))
            command = [sys.executable, '-B', str(entry)]
            before = subprocess.run(command, cwd='/', env={}, capture_output=True, text=True)
            self.assertNotEqual(before.returncode, 0)
            self.assertIn("No module named 'raw_guard'", before.stderr)
            inputs = []
            freeze_dependencies(output, root, inputs)
            after = subprocess.run(command, cwd='/', env={}, capture_output=True, text=True)
            self.assertEqual(after.returncode, 0, after.stderr)
            self.assertEqual(after.stdout.strip(), '0.7')
            self.assertEqual({Path(ref['path']).name for ref in inputs},
                             {'raw_guard.py', 'data_loader.py', 'limits.json'})

    def test_keeps_selected_module_and_closes_its_imports(self):
        with tempfile.TemporaryDirectory() as temporary:
            root, output = Path(temporary) / 'root', Path(temporary) / 'output'
            root.mkdir()
            output.mkdir()
            (root / 'selected.py').write_text('raise RuntimeError("wrong profile")\n')
            selected = 'from guard import value\nPROFILE = "bounded"\n'
            (output / 'selected.py').write_text(selected)
            (root / 'guard.py').write_text('import selected\nvalue = .7\n')
            inputs = []
            freeze_dependencies(output, root, inputs)
            self.assertEqual((output / 'selected.py').read_text(), selected)
            self.assertTrue((output / 'guard.py').exists())
            freeze_dependencies(output, root, inputs)
            self.assertEqual(len(inputs), 1)


if __name__ == '__main__':
    unittest.main()
