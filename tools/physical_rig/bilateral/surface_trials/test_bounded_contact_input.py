import copy
import unittest

from bounded_contact_input import assess, BIN, REQUIRED


def fixture(output_range=2 * BIN, median_range=0.):
    range_ok = output_range <= 4 * BIN + 1e-12
    median_ok = median_range <= BIN + 1e-12
    checks = dict.fromkeys(REQUIRED, True)
    checks['output_C_stationary'] = range_ok and median_ok
    port = dict(window=[10., 13.], range_rad=output_range,
                block_median_range_rad=median_range,
                range_limit_rad=4 * BIN, median_range_limit_rad=BIN,
                checks=dict(range=range_ok, half_second_median_range=median_ok),
                observation_supported=range_ok and median_ok)
    return dict(checks=checks, window=[10., 13.],
                bounded_loaded_surface_response_supported=all(checks.values()),
                original_held=dict(output_observation={'C': port}))


class BoundedInput(unittest.TestCase):
    def test_quiescent_contact_unchanged(self):
        value = fixture()
        original = copy.deepcopy(value)
        result = assess(value)
        self.assertTrue(result['bounded_loaded_contact_supported'])
        self.assertTrue(result['C_quiescent_hold_supported'])
        self.assertEqual(value, original)
        self.assertEqual(result['original_assessment'], original)
        self.assertFalse(result['physical_stiffness_qualified'])
        self.assertFalse(result['whole_cycle_qualified'])
        self.assertEqual(result['historical_credit'], 0)

    def test_bounded_drift_is_not_reported_as_quiescent(self):
        result = assess(fixture(3 * BIN, 2 * BIN))
        self.assertTrue(result['bounded_loaded_contact_supported'])
        self.assertFalse(result['C_quiescent_hold_supported'])
        self.assertFalse(result['original_quiescent_loaded_response_supported'])

    def test_every_other_protected_failure_remains_a_failure(self):
        for key in REQUIRED - {'output_C_stationary'}:
            with self.subTest(key=key):
                value = fixture(3 * BIN, 2 * BIN)
                value['checks'][key] = False
                self.assertFalse(assess(value)['bounded_loaded_contact_supported'])

    def test_full_range_boundary_and_excursion(self):
        self.assertTrue(assess(fixture(4 * BIN, 2 * BIN))['bounded_loaded_contact_supported'])
        self.assertFalse(assess(fixture(4 * BIN + 2e-12, 2 * BIN))['bounded_loaded_contact_supported'])
        self.assertFalse(assess(fixture(5 * BIN, 0.))['bounded_loaded_contact_supported'])

    def test_future_failure_checks_are_preserved(self):
        value = fixture(3 * BIN, 2 * BIN)
        value['checks']['additional_guard'] = False
        self.assertFalse(assess(value)['bounded_loaded_contact_supported'])

    def test_missing_or_nonboolean_check_rejected(self):
        for key in REQUIRED:
            value = fixture()
            del value['checks'][key]
            with self.assertRaises(ValueError):
                assess(value)
        value = fixture()
        value['checks']['B_mean_load_evidence'] = 1
        with self.assertRaises(ValueError):
            assess(value)

    def test_inconsistent_original_result_rejected(self):
        value = fixture(3 * BIN, 2 * BIN)
        value['bounded_loaded_surface_response_supported'] = True
        with self.assertRaises(ValueError):
            assess(value)
        value = fixture()
        value['original_held']['output_observation']['C']['checks']['range'] = False
        with self.assertRaises(ValueError):
            assess(value)

    def test_shorter_or_mismatched_window_rejected(self):
        for window in [[10., 12.], [11., 14.]]:
            value = fixture()
            value['window'] = window
            with self.assertRaises(ValueError):
                assess(value)

    def test_nonfinite_or_negative_measurement_rejected(self):
        for key in ['range_rad', 'block_median_range_rad']:
            for number in [float('nan'), float('inf'), -BIN]:
                value = fixture()
                value['original_held']['output_observation']['C'][key] = number
                with self.assertRaises(ValueError):
                    assess(value)

    def test_changed_limits_rejected(self):
        for key in ['range_limit_rad', 'median_range_limit_rad']:
            value = fixture()
            value['original_held']['output_observation']['C'][key] += BIN
            with self.assertRaises(ValueError):
                assess(value)


if __name__ == '__main__':
    unittest.main()
