"""Reject planned score windows that cannot have their required sample brackets.

This checks the acquisition schedule before hardware startup. Actual raw sample
coverage remains mandatory; a valid schedule cannot establish a passing score.
"""
import math


def check(window, acquisition_windows, *, maximum_gap_s=.020):
    values = [*window, maximum_gap_s]
    if len(window) != 2 or not all(type(v) in (int, float) and math.isfinite(v)
                                   for v in values):
        raise ValueError('Finite score window and sampling gap required')
    lo, hi = window
    if not 0 <= lo < hi or not 0 < maximum_gap_s <= .020:
        raise ValueError('Ordered window and original maximum20ms gap required')
    if not acquisition_windows:
        raise ValueError('Explicit acquisition windows required')
    checks = {}
    for channel, interval in acquisition_windows.items():
        if len(interval) != 2 or not all(type(v) in (int, float) and math.isfinite(v)
                                         for v in interval):
            raise ValueError('Finite acquisition interval required')
        begin, end = interval
        if not 0 <= begin < end:
            raise ValueError('Ordered acquisition interval required')
        checks[channel] = dict(
            left_bracket_possible=begin <= lo - maximum_gap_s,
            right_bracket_possible=hi + maximum_gap_s <= end)
    passed = all(all(row.values()) for row in checks.values())
    return dict(passed=passed, checks=checks, score_window=list(window),
                acquisition_windows=acquisition_windows,
                maximum_gap_s=maximum_gap_s,
                actual_sample_coverage_still_required=True,
                hardware_admission=False, performance_credit=0)
