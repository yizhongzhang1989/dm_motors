"""Full saved-data entry, immutable original scores and prospective credit."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import score_unloaded_burden_scope as scorer
from test_unloaded_burden_following import prepare
from test_unloaded_burden_capture import fixture
from test_unloaded_burden_evidence import MATCHING


class ScopedScorerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.temp.name)
        cls.active = prepare(cls.root/'active')
        cls.passive = fixture(cls.root/'passive', False)
        path = Path(cls.active['following']['path'])
        path.write_text(json.dumps(scorer.following.assess(cls.active)))
        cls.active['following'] = scorer.capture.reference(path)
        cls.contract = {key: scorer.capture.reference(Path(module.__file__)) for key, module in
                        dict(evaluator=scorer.evidence, profile=scorer.profile,
                             capture_adapter=scorer.capture, following_adapter=scorer.following,
                             following_scope=scorer.scope, scorer=scorer).items()}
        cls.contract.update(created_monotonic=90., boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                            matching=scorer.capture.reference(MATCHING),
                            parameters=dict(baseline=cls.active['parameters']))

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_complete_cli_and_preserved_source_score(self):
        for key, value in [('contract', self.contract), ('active', self.active), ('passive', self.passive)]:
            (self.root/(key+'.json')).write_text(json.dumps(value))
        command = [sys.executable, '-B', scorer.__file__]
        for key in ('contract', 'active', 'passive', 'output'):
            command += ['--'+key, str(self.root/(key+'.json'))]
        result = subprocess.run(command, capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)
        score = json.loads((self.root/'output.json').read_text())
        self.assertTrue(score['passed'])
        self.assertFalse(score['lightness_qualified'])
        self.assertEqual(score['capture_loading']['active']['following_scope']['original_score'],
                         scorer.capture.read(self.active['following']))
        second = subprocess.run(command, capture_output=True, text=True, timeout=30)
        self.assertNotEqual(second.returncode, 0)
        self.assertIn('preserve the original', second.stderr)

    def test_historical_capture_rejected_and_diagnostic_cannot_award_credit(self):
        contract = dict(self.contract, created_monotonic=300.)
        with self.assertRaisesRegex(ValueError, 'Historical captures'):
            scorer.score(contract, self.active, self.passive)
        result = scorer.score(contract, self.active, self.passive, diagnostic=True)
        self.assertTrue(result['numerical_pair_result']['passed'])
        self.assertFalse(result['passed'])
        self.assertFalse(result['prospective_capture_eligible'])
        self.assertEqual(result['historical_credit'], 0)

    def test_changed_evaluator_and_wrong_clock_rejected(self):
        contract = copy.deepcopy(self.contract)
        contract['following_scope']['sha256'] = '0'*64
        with self.assertRaisesRegex(ValueError, 'following_scope'):
            scorer.score(contract, self.active, self.passive)
        contract = dict(self.contract, boot_id='other-boot')
        with self.assertRaisesRegex(ValueError, 'another boot'):
            scorer.score(contract, self.active, self.passive)

    def test_supplied_score_cannot_override_actual_recording(self):
        active = copy.deepcopy(self.active)
        saved = scorer.capture.read(active['following'])
        saved['windows'][0]['native']['metrics']['maximum_absolute_error'] = .02
        path = self.root/'tampered-following.json'
        path.write_text(json.dumps(saved))
        active['following'] = scorer.capture.reference(path)
        with self.assertRaisesRegex(ValueError, 'raw recomputation'):
            scorer.load_scoped_capture(active)


if __name__ == '__main__':
    unittest.main()
