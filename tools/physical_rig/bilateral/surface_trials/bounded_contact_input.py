"""Separate bounded loaded contact from a quiescent external loading fixture.

This consumes the original directional surface assessment without changing it.
Only the C output half-second median criterion changes scope. All coverage,
surface, load, A/B stationarity, C native stationarity and C output extrema
requirements remain. Callers must still prove original data and whole-cycle
guards. This is not hardware admission or physical stiffness calibration.
"""
import copy
import math

BIN = 25 / 65535
EPSILON = 1e-12
REQUIRED = {
    'native_A_coverage', 'native_A_stationary',
    'native_B_coverage', 'native_B_stationary',
    'native_C_coverage', 'native_C_stationary',
    'output_A_coverage', 'output_A_stationary',
    'output_B_coverage', 'output_B_stationary',
    'output_C_coverage', 'output_C_stationary',
    'B_reported_coverage', 'B_reported_sustained_load',
    'B_effort_coverage', 'B_mean_load_evidence',
    'registered_native_B_coverage', 'raw_output_B_coverage',
    'native_B_reached_surface_side', 'output_B_reached_surface_side',
    'raw_native_B_original_stationarity', 'native_B_original_penetration_limit',
}


def assess(surface):
    checks = copy.deepcopy(surface['checks'])
    if not REQUIRED <= checks.keys() or any(type(v) is not bool for v in checks.values()):
        raise ValueError('Complete original boolean directional checks required')
    if surface['bounded_loaded_surface_response_supported'] is not all(checks.values()):
        raise ValueError('Original directional result is inconsistent')
    port = surface['original_held']['output_observation']['C']
    window = surface['window']
    if (len(window) != 2 or not all(math.isfinite(x) for x in window)
            or window[1] - window[0] != 3. or list(port['window']) != list(window)):
        raise ValueError('Same complete original three-second window required')
    if port['range_limit_rad'] != 4 * BIN or port['median_range_limit_rad'] != BIN:
        raise ValueError('Original C observation limits required')
    values = (port['range_rad'], port['block_median_range_rad'])
    if not all(math.isfinite(x) and x >= 0 for x in values):
        raise ValueError('Finite original extrema and median range required')
    range_ok = values[0] <= 4 * BIN + EPSILON
    median_ok = values[1] <= BIN + EPSILON
    if (port['checks'] != {'range': range_ok, 'half_second_median_range': median_ok}
            or port['observation_supported'] is not (range_ok and median_ok)
            or checks['output_C_stationary'] is not port['observation_supported']):
        raise ValueError('Original C observation result is inconsistent')
    original_quiescent = checks.pop('output_C_stationary')
    checks['output_C_bounded_range'] = range_ok
    return dict(
        version='bounded_contact_input_v1',
        bounded_loaded_contact_supported=all(checks.values()), checks=checks,
        C_quiescent_hold_supported=original_quiescent,
        original_quiescent_loaded_response_supported=surface['bounded_loaded_surface_response_supported'],
        original_assessment=copy.deepcopy(surface),
        only_scope_change='C output median drift reports quasi-static fixture eligibility separately',
        numeric_thresholds_changed=False, historical_credit=0,
        calibrated_contact_force=False, physical_stiffness_qualified=False,
        whole_cycle_qualified=False, hardware_admission=False,
    )
