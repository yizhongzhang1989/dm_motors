"""Prospective bounded-hold observation; retains the original strict result.

The paired quiet window describes this measurement channel, not calibrated
encoder noise. This does not alter release acceptance or authorize hardware.
"""
import numpy as np
from held_contact_evidence import assess as strict_assess

BIN = 25 / 65535
LIMITS = dict(window_s=2., observation_gap_s=.02, raw_range_rad=4*BIN,
              reference_range_excess_rad=BIN, median_range_rad=2*BIN,
              half_median_drift_rad=BIN, coherent_peak_to_peak_rad=2*BIN,
              median_bin_s=.1, frequency_min_Hz=.5,
              frequency_max_Hz=50., frequency_step_Hz=.25)


def observe(data, window):
    data = np.asarray(data, dtype=float)
    begin, end = window
    if (data.ndim != 2 or data.shape[1] != 2 or not np.isfinite(data).all()
            or np.any(np.diff(data[:, 0]) <= 0)):
        raise ValueError('Finite strictly ordered time/value observations required')
    if not np.isfinite(window).all() or abs(end-begin-2.) > 1e-9:
        raise ValueError('A predeclared two-second observation is required')
    x = data[(data[:, 0] >= begin) & (data[:, 0] < end)]
    covered = bool(len(x) >= 2 and x[0, 0]-begin <= .02
                   and end-x[-1, 0] <= .02 and np.max(np.diff(x[:, 0])) <= .02)
    if not covered:
        return dict(covered=False, samples=len(x), checks=dict(coverage=False))
    t, y = x[:, 0]-begin, x[:, 1]
    medians = [np.median(y[(t >= i*.1) & (t < (i+1)*.1)]) for i in range(20)]
    if not np.isfinite(medians).all():
        return dict(covered=False, samples=len(x), checks=dict(coverage=False))
    # Fit to the original samples; median bins cannot hide coherent vibration.
    amplitudes = []
    centered = y-np.median(y)
    for f in np.arange(.5, 50.01, .25):
        design = np.column_stack((np.ones(len(t)), np.sin(2*np.pi*f*t),
                                  np.cos(2*np.pi*f*t)))
        coefficients = np.linalg.lstsq(design, centered, rcond=None)[0]
        amplitudes.append(2*float(np.hypot(*coefficients[1:])))
    values = dict(raw_range_rad=float(np.ptp(y)),
                  median_range_rad=float(np.ptp(medians)),
                  half_median_drift_rad=float(abs(np.median(y[t >= 1])-np.median(y[t < 1]))),
                  coherent_peak_to_peak_rad=max(amplitudes))
    checks = {k: v <= LIMITS[k]+1e-12 for k, v in values.items()}
    return dict(covered=True, samples=len(x), checks=dict(coverage=True, **checks),
                **values, worst_frequency_Hz=float(.5+.25*np.argmax(amplitudes)))


def assess(series, *, window, quiet_window, contract):
    if quiet_window[1] > window[0]:
        raise ValueError('Quiet reference must precede the held interval')
    strict = strict_assess(series, window=window, contract=contract)
    checks = dict(strict['checks'])
    details = {}
    for axis in 'AC':
        name = 'output_'+axis
        quiet, held = [observe(series[name], w) for w in (quiet_window, window)]
        for phase, observation in [('quiet', quiet), ('held', held)]:
            checks.update({name+'_'+phase+'_'+k: v for k, v in observation['checks'].items()})
        checks[name+'_reference_range_excess'] = bool(quiet['covered'] and held['covered']
            and held['raw_range_rad'] <= quiet['raw_range_rad']+BIN+1e-12)
        details[name] = dict(quiet=quiet, held=held)
        # Only these two observation gates are superseded, explicitly reported.
        del checks[name+'_stationary']
    # The reference itself must show no resolved native movement on all axes.
    for axis in 'ABC':
        quiet = observe(series['native_'+axis], quiet_window)
        checks['native_'+axis+'_quiet_coverage'] = quiet['covered']
        checks['native_'+axis+'_quiet_stationary'] = bool(quiet['covered'] and
            quiet['raw_range_rad'] <= contract['native_range_limits_rad'][axis]+1e-12)
    return dict(held_contact_evidence_supported=all(checks.values()), checks=checks,
                observations=details, strict_original=strict, limits=LIMITS,
                window=list(window), quiet_window=list(quiet_window),
                hardware_admission=False, physical_stiffness_qualified=False,
                scope='Bounded loaded hold at observed channel capability; no calibrated stationarity or independent high-frequency vibration qualification.')
