"""Describe recovery and reversal without detrending away physical movement.

This is saved-data analysis, not a controller, acceptance gate or replacement
for the original five-second ripple score. The terminal median is a descriptive
reference, not a commanded equilibrium. Position is never smoothed or fitted.
"""
import numpy as np


def describe(time, position, *, band_rad, tail_s=.5):
    t = np.asarray(time, dtype=float)
    q = np.asarray(position, dtype=float)
    if (t.ndim != 1 or q.shape != t.shape or len(t) < 3 or
            not np.all(np.isfinite(t)) or not np.all(np.isfinite(q)) or
            np.any(np.diff(t) <= 0) or not np.isfinite(band_rad) or band_rad <= 0 or
            not np.isfinite(tail_s) or tail_s <= 0 or t[-1]-t[0] < 2*tail_s):
        raise ValueError('Finite increasing samples, positive band and two tails required')
    # Subtract the origin first to avoid interpreting a multi-turn coordinate
    # offset as displacement. Interpolation/coverage belongs to the caller.
    x = q-q[0]
    elapsed = t-t[0]
    tail = elapsed > elapsed[-1]-tail_s
    previous = ((elapsed > elapsed[-1]-2*tail_s) &
                (elapsed <= elapsed[-1]-tail_s))
    if np.count_nonzero(tail) < 2 or np.count_nonzero(previous) < 2:
        raise ValueError('Both terminal windows need multiple samples')
    final = float(np.median(x[tail]))
    direction = 1 if final > band_rad else (-1 if final < -band_rad else 0)
    drawdown = float(np.max(np.maximum.accumulate(x)-x))
    drawup = float(np.max(x-np.minimum.accumulate(x)))
    if direction:
        directed = direction*x
        reverse = float(np.max(np.maximum.accumulate(directed)-directed))
        overshoot = float(max(0., np.max(direction*(x-final))))
    else:
        # With no resolved net movement, do not choose a sign which hides a
        # complete oscillation or an out-and-back excursion.
        reverse = max(drawdown, drawup)
        overshoot = float(np.max(abs(x-final)))
    outside = np.flatnonzero(abs(x-final) > band_rad)
    first_inside = int(outside[-1]+1) if len(outside) else 0
    settling = float(elapsed[first_inside]) if first_inside < len(t) else None
    dwell = float(elapsed[-1]-settling) if settling is not None else 0.
    # A final sample landing in the band does not demonstrate settling.
    if dwell < tail_s:
        settling = None
    return dict(duration_s=float(elapsed[-1]), samples=len(t),
                terminal_reference='median of final tail, not commanded equilibrium',
                terminal_tail_s=tail_s, terminal_displacement_rad=final,
                resolved_direction=direction, full_range_rad=float(np.ptp(x)),
                maximum_excursion_rad=float(np.max(abs(x))),
                maximum_reverse_excursion_rad=reverse,
                overshoot_beyond_terminal_rad=overshoot,
                settling_band_rad=band_rad,
                settling_time_with_terminal_dwell_s=settling,
                observed_terminal_dwell_s=dwell,
                terminal_range_rad=float(np.ptp(x[tail])),
                terminal_median_drift_rad=final-float(np.median(x[previous])))
