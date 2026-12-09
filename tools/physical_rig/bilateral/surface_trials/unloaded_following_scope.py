"""Separate observed A/B following from external-loader stroke coverage.

This is the following-validity component of a future unloaded burden assay,
not a replacement for full free-motion coverage. All original windows, START
origins and numerical integrals come from the retained audited adapter. No
measured stroke sets an error tolerance; auxiliary return uses the same fixed
absolute caps. Historical scores and matching eligibility are untouched.
"""
import copy
import math

from unloaded_burden_following import assess as legacy_assess, LIMITS, WINDOWS

VERSION = 'unloaded_following_scope_v1'
POSITION_BIN = 25/65535
MINIMUM_RESOLVED_TRAVEL = 8*POSITION_BIN


def separate(original):
    expected = [(name, [lo, hi]) for name, lo, hi, _ in WINDOWS]
    if [(w['name'], w['window']) for w in original['windows']] != expected:
        raise ValueError('All original fixed windows, including setup return, required')
    if original['absolute_limits'] != LIMITS:
        raise ValueError('Original absolute following limits required')
    global_checks = dict(full_source=original['full26_input'] is True,
                         source_profile=original['current_profile'] is True,
                         free_geometry=original['full_free_clearance']['passed'] is True)
    windows = []
    for row in original['windows']:
        score = row['native']
        metrics = score['metrics']
        checks = dict(raw_window=score['raw_window_coverage'] is True,
                      original_reference_and_lifecycle=score['complete_and_free'] is True)
        for key, limit in LIMITS.items():
            value = metrics.get(key)
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError('Finite original complete-window error metrics required')
            checks[key] = value <= limit + 1e-12
        for axis in ('A', 'B'):
            travel = score['directed_'+axis+'_stroke_rad']
            if type(travel) not in (int, float) or not math.isfinite(travel):
                raise ValueError('Finite actual directed travel required')
            checks[axis+'_resolved_motion'] = travel >= MINIMUM_RESOLVED_TRAVEL-1e-12
        # Retain the original B/A net-progress check; do not infer following
        # merely because both motors happen to lie inside an error envelope.
        checks['net_progress'] = score['checks']['net_progress'] is True
        windows.append(dict(name=row['name'], window=row['window'],
            purpose='setup_return' if row['name']=='setup_return' else 'burden_assay_motion',
            actual_path_supported=all(checks.values()), checks=checks,
            metrics=copy.deepcopy(metrics), limits_rad=dict(LIMITS),
            actual_A_stroke_rad=score['directed_A_stroke_rad'],
            actual_B_stroke_rad=score['directed_B_stroke_rad'],
            loader_requested_stroke_rad=row['requested_stroke_rad'],
            loader_requested_motion_covered=score['declared_motion_completed'],
            original_score_status=score['status']))
    return dict(version=VERSION, global_checks=global_checks, windows=windows,
        actual_following_supported=all(global_checks.values()) and all(w['actual_path_supported'] for w in windows),
        loader_requested_motion_covered=all(w['loader_requested_motion_covered'] for w in windows),
        fixed_absolute_limits=dict(LIMITS), minimum_resolved_travel_rad=MINIMUM_RESOLVED_TRAVEL,
        original_controller_origins=original['original_controller_origins'],
        raw_audit=original['raw_audit'], actual_replay=original['actual_replay'],
        original_score=copy.deepcopy(original), historical_credit=0,
        source_speed_coverage_qualified=False, lightness_qualified=False,
        representative_cycle_credit=0, hardware_admission=False,
        scope='Observed following validity only. Source tracking, motion matching, '
              'burden, repeatability and full usable range require separate evidence.')


def assess(spec):
    return separate(legacy_assess(spec))
