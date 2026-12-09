"""Prospective evidence for release from a stationary, loaded surface region.

Consumes audited time series in their original absolute coordinates. It does
not establish a new contact zero, material identity, or calibrated stiffness.
"""
import numpy as np


def assess(series, *, window, contract):
    begin, end = window
    if not np.isfinite([begin, end]).all() or end <= begin:
        raise ValueError('Finite increasing observation window required')
    gap = contract['required_observation_gap_s']
    if not np.isfinite(gap) or gap <= 0:
        raise ValueError('Positive observation gap required')
    details, checks = {}, {}

    def observed(name):
        data = np.asarray(series[name], dtype=float)
        if data.ndim != 2 or data.shape[1] != 2:
            raise ValueError('Expected time/value columns for ' + name)
        if not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
            raise ValueError('Finite strictly ordered observations required')
        values = data[(data[:, 0] >= begin) & (data[:, 0] <= end)]
        covered = bool(len(values) >= 2 and values[0, 0]-begin <= gap
                       and end-values[-1, 0] <= gap
                       and max(np.diff(values[:, 0])) <= gap)
        checks[name + '_coverage'] = covered
        details[name] = dict(samples=len(values), covered=covered)
        if len(values):
            details[name].update(median=float(np.median(values[:, 1])),
                                 range=float(np.ptp(values[:, 1])))
        return values[:, 1]

    for channel, limit_key in [('native', 'native_range_limits_rad'),
                               ('output', 'output_range_limits_rad')]:
        for axis in 'ABC':
            name = channel + '_' + axis
            values = observed(name)
            checks[name + '_stationary'] = bool(len(values) >= 2 and
                np.ptp(values) <= contract[limit_key][axis] + 1e-12)
            if axis == 'B':
                key = 'native_absolute' if channel == 'native' else 'output_absolute'
                low, high = contract['same_channel_loaded_envelopes'][key]
                checks[name + '_loaded_region'] = bool(len(values) >= 2 and
                    low <= np.median(values) <= high)

    for name in ['B_reported', 'B_effort']:
        values = observed(name)
        fraction = float(np.mean(contract['load_direction_B'] * values >=
                                  contract['load_threshold_Nm'])) if len(values) else 0.
        details[name]['loaded_fraction'] = fraction
        checks[name + '_sustained_load'] = fraction >= contract['minimum_loaded_sample_fraction']

    return dict(held_contact_evidence_supported=all(checks.values()),
                window=[begin, end], checks=checks, observations=details,
                hardware_admission=False, physical_stiffness_qualified=False,
                scope='Stationary loaded response within independent same-channel surface reference; release recovery needs a separate complete AB-active assessment.')
