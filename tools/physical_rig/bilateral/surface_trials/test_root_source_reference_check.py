import hashlib
from pathlib import Path
import tempfile
import unittest

from root_source_reference_check import check


class OuterSourceReferences(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.source = self.root / 'runner.py'
        self.shared = self.root / 'shared-route.json'
        self.shared.write_text('{}')

    def run_check(self, text, **kwargs):
        self.source.write_text(text)
        return check(self.source, dict(W=self.root, **kwargs.pop('bindings', {})), **kwargs)

    def test_shared_route_and_comprehension_are_checked(self):
        result = self.run_check("cfg.update(source_refs=[m.ref(p) for p in (W/'shared-route.json',)])\n"
                                "cfg['source_refs'].extend([m.ref(W/'shared-route.json')])")
        self.assertEqual(result['expressions'], 2)
        self.assertEqual(len(result['references']), 2)

    def test_missing_renamed_route_rejected(self):
        with self.assertRaises(FileNotFoundError):
            self.run_check("cfg.update(source_refs=[m.ref(W/'shared-route.json')])\n"
                           "cfg['source_refs'].extend([m.ref(W/'new-stage-route.json')])")

    def test_generated_output_does_not_exempt_sibling(self):
        with self.assertRaises(FileNotFoundError):
            self.run_check("cfg.update(source_refs=[m.ref(W/'generated'),m.ref(W/'missing')])",
                           generated_paths=[self.root/'generated'])
        result = self.run_check("cfg.update(source_refs=[m.ref(W/'generated')])",
                                generated_paths=[self.root/'generated'])
        self.assertTrue(result['runtime_outputs_require_complete_config_check'])

    def test_existing_pin_is_revalidated(self):
        pin = dict(path=str(self.shared), sha256=hashlib.sha256(b'{}').hexdigest())
        self.shared.write_text('{"changed":true}')
        with self.assertRaisesRegex(ValueError, 'Source reference changed'):
            self.run_check("cfg.update(source_refs=[selection['waveform']])",
                           bindings=dict(selection=dict(waveform=pin)))

    def test_runner_is_not_imported(self):
        result = self.run_check("raise RuntimeError('must not execute')\n"
                                "cfg.update(source_refs=[m.ref(W/'shared-route.json')])")
        self.assertTrue(result['passed'])

    def test_unexpected_call_fails_closed(self):
        with self.assertRaisesRegex(ValueError, 'Only m.ref'):
            self.run_check("cfg.update(source_refs=[launch_hardware()])")


if __name__ == '__main__':
    unittest.main()
