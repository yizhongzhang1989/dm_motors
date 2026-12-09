"""Endpoint assessment after the independent passive raw/STOP audit.

This pure calculation grants no motion admission. Its caller must bind the
actual raw audit, original pretrial snapshot and completed ordinary restore.
It cannot replace the source, raw/typed joins, thermal or withdrawal checks.
"""
import math
import numpy as np

BIN = 25 / 65535
FULL_TRAVEL = .4
LOWER, UPPER = -334.6834718193886, -328.99126610741183


def assess(samples, *, armed, tail_started, tail_finished, initial_native,
           final_native, final_absolute):
    """Samples are original [time, native, velocity, effort, ..., temp, status]."""
    times = (armed, tail_started, tail_finished)
    if (not all(type(t) in (float, int) and math.isfinite(t) for t in times)
            or not armed < tail_started < tail_finished
            or tail_finished-tail_started < 2.):
        raise ValueError('Complete original disabled two-second tail required')
    if any(set(v) != {1, 2, 3} for v in
           (samples, initial_native, final_native, final_absolute)):
        raise ValueError('Three original axes required')
    if not all(math.isfinite(v) for d in (initial_native, final_native, final_absolute)
               for v in d.values()):
        raise ValueError('Finite original coordinates required')
    axes = {}
    for axis in (1, 2, 3):
        x = np.asarray(samples[axis], dtype=float)
        if (x.ndim != 2 or x.shape[1] < 7 or len(x) < 2
                or not np.isfinite(x[:, [0, 1, 2, 3, 5, 6]]).all()
                or np.any(np.diff(x[:, 0]) <= 0)):
            raise ValueError('Ordered finite independent raw samples required')
        full = x[(x[:, 0] >= armed) & (x[:, 0] <= tail_finished)]
        tail = x[(x[:, 0] >= tail_started) & (x[:, 0] <= tail_finished)]
        for lo, hi, rows in ((armed, tail_finished, full),
                             (tail_started, tail_finished, tail)):
            if (len(rows) < 2 or rows[0, 0]-lo >= .020
                    or hi-rows[-1, 0] >= .020 or np.max(np.diff(rows[:, 0])) >= .020):
                raise ValueError('Raw coverage missing from recenter or disabled tail')
        if not np.all(tail[:, 6] == 0):
            raise ValueError('All axes must remain disabled in the complete tail')
        if axis in (1, 2) and not np.all(full[:, 6] == 0):
            raise ValueError('Passive A/B were enabled')
        offset = full[:, 1]-initial_native[axis]
        bounds = {1: (-.020, .35), 2: (-2*BIN, 2*BIN), 3: (-.35, .020)}[axis]
        if np.min(offset) < bounds[0]-1e-12 or np.max(offset) > bounds[1]+1e-12:
            raise ValueError('Raw directional sweep exceeded')
        if (np.max(np.abs(full[:, 2])) > .5 or np.max(np.abs(full[:, 3])) > .8
                or np.max(full[:, 5]) >= (48 if axis == 3 else 50)):
            raise ValueError('Original raw speed, effort or thermal guard exceeded')
        terminal = float(np.median(tail[:, 1]))
        if (np.ptp(tail[:, 1]) > 4*BIN+1e-12
                or abs(final_native[axis]-terminal) > 2*BIN+1e-12):
            raise ValueError('Disabled endpoint not stable or not retained after restore')
        travel = terminal-initial_native[axis]
        target = {1: (.28, .32), 2: (-2*BIN, 2*BIN), 3: (-.32, -.28)}[axis]
        if not target[0]-1e-12 <= travel <= target[1]+1e-12:
            raise ValueError('Actual endpoint does not achieve the declared recenter')
        axes[str(axis)] = dict(travel_rad=travel, tail_range_rad=float(np.ptp(tail[:, 1])),
                              tail_samples=len(tail), final_native=final_native[axis])
    if abs(axes['1']['travel_rad']+axes['3']['travel_rad']) > .005:
        raise ValueError('A/C opposing travel inconsistent')
    for axis in (1, 3):
        for domain in (final_native, final_absolute):
            q = domain[axis]
            if not -12.5+BIN <= q-FULL_TRAVEL < q+FULL_TRAVEL <= 12.5-BIN:
                raise ValueError('Original full-cycle native headroom not restored')
    if not LOWER+.15+2*BIN <= final_absolute[2] <= UPPER-.15-2*BIN:
        raise ValueError('Stationary B reserve not retained')
    return dict(passed=True, axes=axes, original_full_headroom_restored=True,
                physical_protocol_audit_separately_required=True,
                bilateral_credit=0, lightness_credit=0, hardware_admission=False)
