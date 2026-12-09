"""Prospective slow-stroke motion and recovery checks on validated samples.

Each axis supplies time, position, reported torque and decoded native estimate.
Raw provenance and packet matching remain the caller's separate responsibility.
Effort includes the loading motor and transmission; it is not calibrated hand
force. The original full-window ripple scores remain separate and unchanged.
"""
import numpy as np

from release_recovery import describe
from unloaded_slow_stroke import MOTION_WINDOWS, POSITION_BIN


def analyze(samples, *, go, zero):
    if set(samples) != {1, 2, 3} or not np.isfinite(go) or not np.isfinite(zero):
        raise ValueError('Three axes and finite event times required')
    data = {a: np.asarray(v, dtype=float) for a, v in samples.items()}
    for v in data.values():
        if (v.ndim != 2 or v.shape[0] != 4 or v.shape[1] < 3
                or not np.all(np.isfinite(v)) or np.any(np.diff(v[0]) <= 0)
                or np.max(np.diff(v[0])) >= .020
                or v[0, 0] > go or v[0, -1] < zero + 5):
            raise ValueError('Continuous finite acquired coverage required')
    windows = []
    for lo, hi, segment_lo, segment_hi, first_code, last_code in MOTION_WINDOWS:
        count = round((hi - lo) / .1)
        grid = go + lo + np.arange(count + 1) * .1
        slope = (last_code - first_code) * POSITION_BIN / (segment_hi - segment_lo)
        expected = abs(slope) * .1
        sign = 1 if slope > 0 else -1
        axes = {}
        for axis, v in data.items():
            position = np.interp(grid, v[0], v[1])
            progress = np.diff(position) * sign * (1 if axis == 3 else -1)
            fraction = progress / expected
            good = float(np.mean((fraction >= .5) & (fraction <= 1.5)))
            reverse = float(np.mean(progress < -1e-12))
            axes[axis] = dict(
                intervals=count, expected_progress_rad=expected,
                fraction_within_half_to_one_and_half=good,
                reverse_fraction=reverse,
                near_zero_fraction=float(np.mean(abs(progress) < POSITION_BIN / 2)),
                progress_fraction_p05_p50_p95=np.percentile(fraction, [5, 50, 95]).tolist(),
                passed=good >= .9 and reverse <= .01)
        # A regular grid avoids weighting irregular callbacks as equal durations.
        effort_grid = go + lo + np.arange(round((hi - lo) * 500) + 1) / 500
        c = data[3]
        position = np.interp(effort_grid, c[0], c[1])
        delta = np.diff(position)
        effort = {}
        for index, name in ((2, 'reported'), (3, 'native_estimate')):
            torque = np.interp(effort_grid, c[0], c[index])
            midpoint = .5 * (torque[:-1] + torque[1:])
            effort[name] = dict(
                absolute_p50_p95_Nm=np.percentile(abs(torque), [50, 95]).tolist(),
                signed_work_J=float(np.sum(midpoint * delta)),
                absolute_work_J=float(np.sum(abs(midpoint * delta))))
        windows.append(dict(begin=go + lo, end=go + hi, axes=axes, C_effort=effort,
                            C_net_displacement_rad=float(position[-1] - position[0]),
                            C_sampled_path_rad=float(np.sum(abs(delta))),
                            passed=all(v['passed'] for v in axes.values())))
    grid = zero + np.arange(2501) / 500
    positions = {a: np.interp(grid, v[0], v[1]) for a, v in data.items()}
    signals = {str(a): v for a, v in positions.items()}
    signals['relative'] = positions[1] - positions[2]
    recovery = {}
    for name, position in signals.items():
        r = describe(np.arange(2501) / 500, position, band_rad=2 * POSITION_BIN)
        overshoot_limit = max(2 * POSITION_BIN, .1 * abs(r['terminal_displacement_rad']))
        checks = dict(
            settling=r['settling_time_with_terminal_dwell_s'] is not None
            and r['settling_time_with_terminal_dwell_s'] <= .5,
            dwell=r['observed_terminal_dwell_s'] >= 4.5,
            terminal_range=r['terminal_range_rad'] <= 2 * POSITION_BIN,
            median_drift=abs(r['terminal_median_drift_rad']) <= POSITION_BIN,
            overshoot=r['overshoot_beyond_terminal_rad'] <= overshoot_limit)
        recovery[name] = dict(metrics=r, checks=checks,
                              overshoot_limit_rad=overshoot_limit, passed=all(checks.values()))
    return dict(windows=windows, recovery=recovery,
                all_sustained_motion_passed=all(w['passed'] for w in windows),
                all_recovery_passed=all(v['passed'] for v in recovery.values()),
                hardware_admission=False, lightness_qualified=False,
                scope='Prospective motion/recovery criteria; original ripple scores separate. '
                'Terminal median is not commanded equilibrium. Effort includes loader friction; '
                'sampled work/path retain encoder quantization and are not calibrated hand effort.')
