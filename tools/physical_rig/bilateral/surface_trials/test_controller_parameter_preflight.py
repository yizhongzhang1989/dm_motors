import json
from pathlib import Path
import tempfile
import unittest

from controller_parameter_preflight import check_bundle, literal_fixed, read_parameters, require_equal


class ParameterPreflightTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.selected = {'stiffness': 1000.0, 'spring_high_frequency_ratio': .05,
                         'spring_transition_time': 1.5, 'enabled': True}
        self.paths = [self.root / name for name in
                      ('selected.json', 'trial.json', 'supervisor.py', 'recorder.py', 'measurement.json')]
        self.paths[0].write_text(json.dumps(self.selected))
        self.write_copies(self.selected)

    def write_copies(self, values):
        self.paths[1].write_text(json.dumps(values))
        for path in self.paths[2:4]:
            path.write_text('FIXED = ' + repr(values) + '\n')
        self.paths[4].write_text(json.dumps({'parameters': values}))

    def check(self):
        return check_bundle(*self.paths, self.root / 'timing.csv')

    def test_selected_bundle_and_trace_path(self):
        result = self.check()
        self.assertEqual(result['expected_parameters'], dict(self.selected, timing_trace_file=str(self.root / 'timing.csv')))
        self.assertFalse(result['hardware_admission'])

    def test_all_copies_agree_on_wrong_stiffness(self):
        self.write_copies(dict(self.selected, stiffness=20.0))
        with self.assertRaisesRegex(ValueError, 'stiffness'):
            self.check()

    def test_independent_recorder_mismatch(self):
        self.paths[3].write_text('FIXED = ' + repr(dict(self.selected, spring_transition_time=.5)))
        with self.assertRaisesRegex(ValueError, 'recorder.*spring_transition_time'):
            self.check()

    def test_measurement_mismatch(self):
        self.paths[4].write_text(json.dumps({'parameters': dict(self.selected, stiffness=20.0)}))
        with self.assertRaisesRegex(ValueError, 'measurement'):
            self.check()

    def test_full_key_set_and_types(self):
        for actual in ({'stiffness': 1000.0}, dict(self.selected, extra=0.0),
                       dict(self.selected, enabled=1), dict(self.selected, stiffness=1000)):
            with self.subTest(actual=actual), self.assertRaises(ValueError):
                require_equal(self.selected, actual, 'readback')

    def test_nonfinite_rejected(self):
        with self.assertRaises(ValueError):
            require_equal(self.selected, dict(self.selected, stiffness=float('nan')), 'readback')

    def test_duplicate_json_rejected(self):
        self.paths[0].write_text('{"stiffness":20.0,"stiffness":1000.0}')
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            read_parameters(self.paths[0])

    def test_no_execution(self):
        self.paths[2].write_text('raise RuntimeError("must not execute")\nFIXED = ' + repr(self.selected))
        self.assertEqual(literal_fixed(self.paths[2]), self.selected)

    def test_duplicate_assignment_and_mutation_rejected(self):
        for suffix in ('\nFIXED = {}', '\nFIXED.update({})', '\nFIXED["stiffness"] = 20.0'):
            with self.subTest(suffix=suffix), self.assertRaises(ValueError):
                self.paths[2].write_text('FIXED = ' + repr(self.selected) + suffix)
                literal_fixed(self.paths[2])

    def test_duplicate_literal_key_rejected(self):
        self.paths[2].write_text('FIXED = {"stiffness":20.0,"stiffness":1000.0}')
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            literal_fixed(self.paths[2])


if __name__ == '__main__':
    unittest.main()
