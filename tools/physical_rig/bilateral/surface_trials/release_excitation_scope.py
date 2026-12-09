"""Separate moving input excitation from all-axis moving-release coverage.

Call only on the current capture's saved_witnessed_c_motion result, after its
raw/source/lifecycle validation. This classifies excitation, never stability.
It neither changes the original motion score nor grants repeat credit.
"""
import math

VERSION = 'input_release_and_all_axis_stress_v1'
RAW_VERSION = 'raw_applied_C_context_P123_D1638_fixed26_v1'
WINDOWS = {'0.02': (1, 5), '0.1': (4, 31)}


def classify(proof):
    if (proof.get('version') != RAW_VERSION or
            proof.get('applied_C_context_verified') is not True or
            proof.get('error') is not None):
        raise ValueError('Complete current raw/source motion context required')
    axes = proof.get('windows', {})
    if set(axes) != {'1', '2', '3'}:
        raise ValueError('All three observed axes required')
    for axis, windows in axes.items():
        if set(windows) != set(WINDOWS):
            raise ValueError('Both original motion intervals required')
        for duration, (needed, count) in WINDOWS.items():
            row = windows[duration]
            bins = row['directed_bins']
            if (isinstance(bins, bool) or not isinstance(bins, (int, float)) or
                    not math.isfinite(bins) or row['required_bins'] != needed or
                    type(row['samples']) is not int or row['samples'] < count):
                raise ValueError('Original motion magnitude/count contract differs')
            begin, end = row['first_receive_time'], row['last_receive_time']
            if not all(type(v) in (int, float) and math.isfinite(v) for v in (begin, end)):
                raise ValueError('Finite acquisition times required')
            if not 0 <= begin < end or end-begin > float(duration):
                raise ValueError('Original acquisition interval differs')
            if type(row['passed']) is not bool or row['passed'] != (bins >= needed-1e-6):
                raise ValueError('Original motion score contradicts its measured bins')
    stress = all(row['passed'] for windows in axes.values() for row in windows.values())
    if proof.get('passed') is not stress or proof.get('actual_moving_supported') is not stress:
        raise ValueError('Original aggregate motion score differs')
    input_moving = all(row['passed'] for axis in ('1', '3') for row in axes[axis].values())
    return {'version': VERSION, 'input_moving_release_eligible': input_moving,
            'all_axis_moving_stress_covered': stress,
            'original_all_axis_score_unchanged': True,
            'follower_motion_windows': axes['2'],
            'stability_qualified': False, 'complete_cycle_qualified': False,
            'historical_repeat_credit': 0, 'hardware_admission': False,
            'scope': 'A and mechanically connected input C establish moving input; '
                     'B motion additionally classifies the all-axis stress case. '
                     'Independent contact, complete following, four full release '
                     'scores and safe restoration remain mandatory.'}
