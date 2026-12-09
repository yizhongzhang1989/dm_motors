"""Finite, uniformly sampled position evidence of slow movement quality.

This complements the original >=3Hz ripple and five-second mean-rate metrics.
It does not infer hand force, instantaneous velocity, or physical contact.
"""
import math
import numpy as np

BIN = 25. / 65535.
WINDOW_SECONDS = .1


def measure(position, *, sample_period, expected_rate):
    q = np.asarray(position, dtype=float)
    if (q.ndim != 1 or not np.all(np.isfinite(q)) or
            not math.isfinite(sample_period) or sample_period <= 0 or
            not math.isfinite(expected_rate) or expected_rate == 0):
        raise ValueError('Finite positions, positive cadence and nonzero signed rate required')
    lag = round(WINDOW_SECONDS/sample_period)
    if lag < 1 or abs(lag*sample_period-WINDOW_SECONDS) > 1e-12 or len(q) <= lag:
        raise ValueError('Require exact100ms windows and sufficient samples')
    expected = abs(expected_rate)*WINDOW_SECONDS
    if expected < 4*BIN:
        raise ValueError('Expected window travel must resolve at least four encoder bins')
    progress = np.sign(expected_rate)*(q[lag:]-q[:-lag])
    ratio = progress/expected
    uniform = (ratio >= .5) & (ratio <= 1.5)
    unresolved = abs(progress) <= BIN
    reverse = progress < -BIN
    run = maximum = 0
    for flag in unresolved:
        run = run+1 if flag else 0
        maximum = max(maximum,run)
    uniform_fraction = float(np.mean(uniform))
    reverse_fraction = float(np.mean(reverse))
    unresolved_start_run = maximum*sample_period
    return dict(window_seconds=WINDOW_SECONDS, intervals=len(progress),
        signed_expected_rate=expected_rate, expected_window_travel_mrad=expected*1000,
        progress_ratio_p05_p50_p95=np.percentile(ratio,[5,50,95]).tolist(),
        uniform_fraction=uniform_fraction, unresolved_fraction=float(np.mean(unresolved)),
        reverse_fraction=reverse_fraction,
        longest_unresolved_window_start_run_s=unresolved_start_run,
        passed=uniform_fraction >= .9 and reverse_fraction <= .01 and unresolved_start_run <= .1,
        interpretation='>=90% of100ms displacements within50-150% requested signed progress; <=1% resolved reversals; <=100ms contiguous unresolved window-start times. Overlapping-window diagnostic, not independent samples or instantaneous motion proof.')
