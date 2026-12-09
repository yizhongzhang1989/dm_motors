"""Scope separation retains fixed limits, windows and actual motion evidence."""
import copy
import tempfile
from pathlib import Path
import unittest

import unloaded_following_scope as scope
from test_unloaded_burden_following import prepare
from unloaded_burden_following import assess as original_assess


class FollowingScopeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.spec = prepare(Path(cls.temp.name)/'active')
        cls.original = original_assess(cls.spec)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_complete_real_adapter_entry_preserves_original(self):
        result = scope.assess(self.spec)
        self.assertEqual(result['original_score'], self.original)
        self.assertTrue(result['actual_following_supported'])
        self.assertNotIn('passed', result)
        self.assertFalse(result['lightness_qualified'])

    def test_loader_shortfall_does_not_change_actual_following(self):
        original = copy.deepcopy(self.original)
        for row in original['windows']:
            row['native']['declared_motion_completed'] = False
            row['native']['status'] = 'not_covered'
            row['passed'] = False
        original['passed'] = False
        result = scope.separate(original)
        self.assertTrue(result['actual_following_supported'])
        self.assertFalse(result['loader_requested_motion_covered'])
        self.assertFalse(result['original_score']['passed'])
        self.assertEqual(result['historical_credit'], 0)

    def test_short_auxiliary_return_does_not_refit_error_limits(self):
        original = copy.deepcopy(self.original)
        row = original['windows'][-1]
        row['native']['metrics']['maximum_absolute_error'] = .003
        row['native']['metrics']['time_weighted_RMS_error'] = .002
        row['native']['status'] = 'failed'
        result = scope.separate(original)
        self.assertTrue(result['windows'][-1]['actual_path_supported'])
        self.assertEqual(result['windows'][-1]['limits_rad'], scope.LIMITS)

    def test_whole_window_outlier_and_failed_net_progress_reject(self):
        for key in scope.LIMITS:
            original = copy.deepcopy(self.original)
            original['windows'][-1]['native']['metrics'][key] = scope.LIMITS[key]+1e-5
            self.assertFalse(scope.separate(original)['actual_following_supported'])
        original = copy.deepcopy(self.original)
        original['windows'][0]['native']['checks']['net_progress'] = False
        self.assertFalse(scope.separate(original)['actual_following_supported'])

    def test_no_motion_missing_window_or_coverage_cannot_pass(self):
        original = copy.deepcopy(self.original)
        original['windows'][0]['native']['directed_A_stroke_rad'] = 0.
        self.assertFalse(scope.separate(original)['actual_following_supported'])
        original = copy.deepcopy(self.original)
        original['windows'][0]['native']['raw_window_coverage'] = False
        self.assertFalse(scope.separate(original)['actual_following_supported'])
        original['windows'].pop()
        with self.assertRaisesRegex(ValueError, 'fixed windows'):
            scope.separate(original)

    def test_nonfinite_metric_and_changed_caps_rejected(self):
        for value in (float('nan'), float('inf'), -1.):
            original = copy.deepcopy(self.original)
            original['windows'][0]['native']['metrics']['maximum_absolute_error'] = value
            with self.assertRaisesRegex(ValueError, 'Finite'):
                scope.separate(original)
        original = copy.deepcopy(self.original)
        original['absolute_limits']['maximum_absolute_error'] *= 2
        with self.assertRaisesRegex(ValueError, 'absolute'):
            scope.separate(original)


if __name__ == '__main__':
    unittest.main()
