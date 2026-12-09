"""Separate actual A-to-B progress from coverage of a requested speed stratum.

This evaluates a predeclared, independently observed free-motion window.
It cannot establish hand effort, contact stiffness or whole-system usability.
"""
import math


def evaluate(bins, *, begin, end, direction, free_verified, bin_seconds=0.1,
             position_bin=25 / 65535, requested_speed=0.05,
             speed_tolerance_fraction=0.2, good_fraction=0.9,
             reverse_fraction=0.01):
    if direction not in (-1, 1) or not end > begin or bin_seconds <= 0:
        raise ValueError("Invalid declared window or direction")
    total = round((end - begin) / bin_seconds)
    if total < 1 or abs(total * bin_seconds - (end - begin)) > 1e-9:
        raise ValueError("Window must contain a whole number of bins")
    if len(bins) != total:
        raise ValueError("Retain every declared bin, including missing observations")
    if not (position_bin > 0 and requested_speed > 0
            and 0 < speed_tolerance_fraction < 1
            and 0 < good_fraction <= 1 and 0 <= reverse_fraction < 1):
        raise ValueError("Invalid scoring parameters")
    counts = dict(completed=0, eligible=0, good=0, reverse=0,
                  speed_matched=0, speed_matched_good=0)
    details = []
    for index, row in enumerate(bins):
        lo = begin + index * bin_seconds
        if abs(row['begin'] - lo) > 1e-9 or abs(row['end'] - lo - bin_seconds) > 1e-9:
            raise ValueError("Bins must cover the declared window in order")
        if not row.get('completed', True):
            details.append(dict(index=index, completed=False))
            continue
        da, db = row['A_delta'], row['B_delta']
        if not math.isfinite(da) or not math.isfinite(db):
            raise ValueError("Nonfinite observed displacement")
        eligible = direction * da + 1e-12 >= 4 * position_bin
        ratio = db / da if eligible else None
        good = eligible and 0.5 <= ratio <= 1.5
        reverse = direction * db < 0
        matched = eligible and abs(abs(da) / bin_seconds - requested_speed) <= requested_speed * speed_tolerance_fraction
        for name, value in dict(completed=True, eligible=eligible, good=good,
                                reverse=reverse, speed_matched=matched,
                                speed_matched_good=matched and good).items():
            counts[name] += int(value)
        details.append(dict(index=index, completed=True, eligible=eligible,
                            progress_ratio=ratio, good=good, reverse=reverse,
                            speed_matched=matched))
    complete = counts['completed'] == total
    observed = complete and free_verified
    progress_ok = counts['good'] / total >= good_fraction and counts['reverse'] / total <= reverse_fraction
    speed_covered = counts['speed_matched'] / total >= good_fraction
    conditional = (counts['speed_matched_good'] / counts['speed_matched']
                   if counts['speed_matched'] else None)
    speed_ok = speed_covered and conditional is not None and conditional >= good_fraction
    return dict(
        window=[begin, end], direction=direction, total_bins=total, counts=counts,
        complete_window=complete, actual_free_verified=bool(free_verified),
        whole_window_good_fraction=counts['good'] / total,
        whole_window_following=('passed' if progress_ok else 'failed') if observed else 'inconclusive',
        requested_speed=requested_speed,
        requested_speed_coverage=counts['speed_matched'] / total,
        requested_speed_covered=bool(observed and speed_covered),
        conditional_speed_following_fraction=conditional,
        following_at_requested_speed=(('passed' if speed_ok else 'failed')
                                      if observed and speed_covered else 'not_covered'),
        details=details,
        lightness_qualified=False, full_usability_qualified=False,
        scope='Actual-window following and requested-speed coverage are separate; missing/paused bins remain in the full denominator.')
