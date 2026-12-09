"""Predeclared free-speed measurements on provenance-checked samples.

Caller supplies time, position, reported torque and native effort per axis.
Position-progress grids do not replace the raw-extrema release evaluator.
"""
import numpy as np
from free_bidirectional_005 import MOTION_WINDOWS, LEGS, POSITION_BIN
from motion_uniformity import measure


def analyze(samples, go):
    if set(samples) != {1, 2, 3} or not np.isfinite(go):
        raise ValueError('Three axes and a finite input start required')
    data = {a: np.asarray(v, dtype=float) for a, v in samples.items()}
    for values in data.values():
        if (values.ndim != 2 or values.shape[1] != 4 or len(values) < 3
                or not np.all(np.isfinite(values))
                or np.any(np.diff(values[:, 0]) <= 0)
                or np.max(np.diff(values[:, 0])) >= .020
                or values[0, 0] > go+1.5 or values[-1, 0] < go+20.5):
            raise ValueError('Finite ordered samples must cover every speed leg')
    windows = []
    for lo, hi, rate in MOTION_WINDOWS:
        grid = go+lo+np.arange(round((hi-lo)*500)+1)/500
        positions = {a: np.interp(grid, values[:, 0], values[:, 1])
                     for a, values in data.items()}
        axes = {}
        # Match actual A movement, not the commanded loader speed. These
        # strata describe effort availability; no baseline means no pass.
        a_speed = np.diff(np.interp(grid[::50], data[1][:, 0], data[1][:, 1]))/.1
        matched = np.abs(a_speed+rate) <= .2*abs(rate)
        for axis, values in data.items():
            expected = rate if axis == 3 else -rate
            metric = measure(positions[axis], sample_period=.002, expected_rate=expected)
            metric['nominal_motion_passed'] = (metric['uniform_fraction'] >= .9
                                                   and metric['reverse_fraction'] <= .01)
            raw_times = np.concatenate(([go+lo], values[(values[:, 0] > go+lo)
                & (values[:, 0] < go+hi), 0], [go+hi]))
            raw_q = np.interp(raw_times, values[:, 0], values[:, 1])
            delta = np.diff(raw_q)
            effort = {}
            for col, name in ((2, 'reported'), (3, 'native_estimate')):
                torque = np.interp(grid, values[:, 0], values[:, col])
                raw_torque = np.interp(raw_times, values[:, 0], values[:, col])
                midpoint = (raw_torque[:-1]+raw_torque[1:])/2
                coarse_torque = np.interp(grid[::50][:-1]+.05, values[:, 0], values[:, col])
                selected = coarse_torque[matched]
                effort[name] = dict(absolute_p50_p95_Nm=np.percentile(abs(torque), [50, 95]).tolist(),
                    signed_work_J=float(np.sum(midpoint*delta)),
                    absolute_work_J=float(np.sum(abs(midpoint*delta))),
                    matched_actual_A_speed_absolute_median_Nm=(float(np.median(abs(selected))) if len(selected) else None))
            axes[axis] = dict(motion=metric, effort=effort,
                sampled_path_rad=float(np.sum(abs(delta))),
                net_displacement_rad=float(raw_q[-1]-raw_q[0]))
        windows.append(dict(begin=lo, end=hi, C_target_rate=rate, axes=axes,
            actual_A_speed_match=dict(tolerance_fraction=.2, intervals=len(matched),
                matched_intervals=int(sum(matched)), fraction=float(np.mean(matched))),
            nominal_A_B_passed=all(axes[a]['motion']['nominal_motion_passed'] for a in (1, 2))))
    for window in windows:
        lo, hi, rate = window['begin'], window['end'], window['C_target_rate']
        grid = go+lo+np.arange(round((hi-lo)*500)+1)/500
        q = {a: np.interp(grid, values[:, 0], values[:, 1]) for a, values in data.items()}
        signed = {a: (v[50:]-v[:-50])*np.sign(rate)*(1 if a==3 else -1)
                  for a, v in q.items()}
        resolved = signed[1] >= 4*POSITION_BIN
        speed_matched = resolved & (np.abs(signed[1]/.1-abs(rate)) <= .2*abs(rate))
        following = {}
        for label, selected in [('all_resolved_A', resolved), ('at_actual_A_speed', speed_matched)]:
            ratios = signed[2][selected]/signed[1][selected]
            good = None if not len(ratios) else float(np.mean((ratios >= .5) & (ratios <= 1.5)))
            reverse = None if not len(ratios) else float(np.mean(signed[2][selected] < -POSITION_BIN))
            following[label] = dict(total_windows=len(selected), selected_windows=int(sum(selected)),
                coverage_fraction=float(np.mean(selected)), good_progress_fraction=good,
                reverse_fraction=reverse, progress_ratio_p05_p50_p95=None if not len(ratios) else np.percentile(ratios,[5,50,95]).tolist(),
                numerically_passed=None if good is None else bool(good>=.9 and reverse<=.01))
        window['B_follows_actual_A'] = following
        window['nominal_uniformity_is_fixture_metric'] = True
    onset = []
    for start, duration, rate in LEGS:
        axes = {}
        for axis, values in data.items():
            selected = values[(values[:, 0] >= go+start) & (values[:, 0] <= go+start+duration)]
            initial = np.interp(go+start, values[:, 0], values[:, 1])
            sign = np.sign(rate)*(1 if axis == 3 else -1)
            candidates = np.flatnonzero(sign*(selected[:, 1]-initial) >= 4*POSITION_BIN)
            index = int(candidates[0]) if len(candidates) else None
            axes[axis] = dict(onset_delay_s=None if index is None else float(selected[index, 0]-go-start),
                reported_abs_peak_before_onset_Nm=None if index is None else float(max(abs(selected[:index+1, 2]))),
                native_abs_peak_before_onset_Nm=None if index is None else float(max(abs(selected[:index+1, 3]))))
        onset.append(dict(start=start, C_target_rate=rate, axes=axes))
    return dict(windows=windows, onset=onset,
        all_nominal_fixture_motion_passed=all(w['nominal_A_B_passed'] for w in windows),
        hardware_admission=False, lightness_qualified=False, baseline_available=False,
        scope='100ms displacement windows retain existing quantization-aware measure. '
              'Nominal input tracking is a fixture metric. B follows actual A: >=90% half-to-one-and-half progress, <=1% resolved reversals; report all resolved A and the predeclared actual speed stratum. Counts/coverage are mandatory; overlapping windows are not independent repeats. '
              'Unresolved-window run remains a separate diagnostic. Effort/work include loader and '
              'transmission losses; native path includes quantization. No calibrated hand-force claim '
              'or lightness pass without a matched same-fixture reference.')
