"""Experimental finite-window measurement; NOT qualified for control use.

Version 1 was rejected in session292: three AB415 windows with output81
motion were classified as settled by the compact-only metric. The frozen
experiment and its rejection remain in session292-settling001. No running
controller imports this module. A separate dual-sensor candidate remains
diagnostic only.

This is a measurement, not a control law or a hardware admission decision.
Times are distinct raw receive timestamps, positions are decoded radians,
and velocities retain the device's floor-coded half-bin offset.
"""
import bisect
import math
import statistics

POSITION_STEP = 25 / 65535
VELOCITY_STEP = 100 / 4095
SPEC = dict(version='quantized-window-v1', window_ns=100_000_000,
            average_ns=20_000_000, average_step_ns=2_000_000,
            maximum_gap_ns=20_000_000, boundary_age_ns=4_000_000,
            minimum_samples=30, position_span_bins=2,
            position_median_drift_bins=1, averaged_velocity_bins=1,
            instantaneous_velocity_bins=3)


def measure(samples, end_ns):
    """Return validity and settling independently; reject gaps and ambiguity."""
    rows = list(samples)
    if not rows or any(len(r) != 3 or not all(math.isfinite(x) for x in r)
                       for r in rows):
        return dict(valid=False, settled=False, reason='nonfinite or missing data')
    times = [r[0] for r in rows]
    if any(b <= a for a, b in zip(times, times[1:])):
        return dict(valid=False, settled=False, reason='nonunique chronology')
    start = end_ns - SPEC['window_ns']
    lo = bisect.bisect_right(times, start) - 1
    hi = bisect.bisect_right(times, end_ns)
    if lo < 0 or hi <= lo:
        return dict(valid=False, settled=False, reason='window not covered')
    rows = rows[lo:hi]
    if (start - rows[0][0] > SPEC['boundary_age_ns'] or
            end_ns - rows[-1][0] > SPEC['boundary_age_ns'] or
            len(rows) - 1 < SPEC['minimum_samples'] or
            max(b[0] - a[0] for a, b in zip(rows, rows[1:])) >= SPEC['maximum_gap_ns']):
        return dict(valid=False, settled=False, reason='coverage or freshness')
    positions = [r[1] for r in rows]
    first = [q for t, q, _ in rows if t <= start + 25_000_000]
    last = [q for t, q, _ in rows if t >= end_ns - 25_000_000]
    if not first or not last:
        return dict(valid=False, settled=False, reason='missing edge samples')
    velocities = [r[2] + VELOCITY_STEP / 2 for r in rows]
    span = max(positions) - min(positions)
    drift = abs(statistics.median(last) - statistics.median(first))
    maximum_average = 0.
    for stop in range(start + SPEC['average_ns'], end_ns + 1, SPEC['average_step_ns']):
        begin = stop - SPEC['average_ns']
        integral = 0.
        for i, row in enumerate(rows):
            left = max(begin, row[0])
            right = min(stop, rows[i + 1][0] if i + 1 < len(rows) else end_ns)
            if right > left:
                integral += velocities[i] * (right - left)
        maximum_average = max(maximum_average, abs(integral / SPEC['average_ns']))
    peak = max(abs(v) for v in velocities)
    checks = dict(position_span=span <= 2 * POSITION_STEP + 1e-12,
                  median_drift=drift <= POSITION_STEP + 1e-12,
                  averaged_velocity=maximum_average <= VELOCITY_STEP + 1e-12,
                  instantaneous_velocity=peak <= 3 * VELOCITY_STEP + 1e-12)
    return dict(valid=True, settled=all(checks.values()), checks=checks,
                samples=len(rows), position_span=span, median_drift=drift,
                maximum_average_velocity=maximum_average,
                maximum_centered_velocity=peak, window_end_ns=end_ns)
