"""Causal, sampled loaded-contact continuity after an interior hold window.

This supplements, never replaces, the full three-second held assessment and
the raw constant-source history. Only samples strictly before the first raw
zero enter this assay. The original 20 ms coverage bound remains explicit;
this is not continuous-time contact proof or calibrated force measurement.
"""
import math

import numpy as np

BIN = 25 / 65535
TORQUE_BIN = 20 / 4095
MAX_GAP = .020
FACE = -328.99126610741183
POSITION_LIMITS = {
    'native_A': 2*BIN, 'native_B': 2*BIN, 'native_C': 2*BIN,
    'output_A': 4*BIN, 'output_B': .0032, 'output_C': 4*BIN,
}


def assess(series, targets, *, hold_window, removal_time,
           native_B_lower, output_B_lower, mean_load_assess,
           held_contact_verified=False, raw_context_verified=False,
           loaded_source_verified=False):
    """Use absolute positions in the independently registered active epoch.

    The caller binds the two lower bounds to the original independent surface
    reference and supplies the unchanged variable-D load scorer. Source history
    must verify every raw C command from 6 s through the actual first zero.
    """
    flags = (held_contact_verified, raw_context_verified, loaded_source_verified)
    if any(type(x) is not bool for x in flags):
        raise ValueError('Explicit boolean provenance and eligibility required')
    lo, hi = hold_window
    values = (lo, hi, removal_time, native_B_lower, output_B_lower)
    if (not all(type(x) in (int, float) and math.isfinite(x) for x in values)
            or hi-lo != 3. or not 0 <= lo < hi < removal_time
            or removal_time-hi > .1
            or not FACE-.05 <= native_B_lower <= FACE+.05
            or not FACE-.05 <= output_B_lower <= FACE+.05):
        raise ValueError('Interior three-second hold and registered positive bounds required')

    def causal(data, columns):
        x = np.asarray(data, dtype=float)
        if (x.ndim != 2 or x.shape[1] != columns or len(x) < 2
                or not np.isfinite(x).all() or np.any(np.diff(x[:, 0]) <= 0)):
            raise ValueError('Finite strictly ordered observations required')
        x = x[x[:, 0] < removal_time]
        if len(x) < 2:
            raise ValueError('At least two causal observations required')
        return x

    def coverage(x, start):
        y = x[x[:, 0] >= start]
        covered = bool(len(y) >= 2 and y[0, 0]-start <= MAX_GAP
                       and removal_time-y[-1, 0] <= MAX_GAP
                       and np.max(np.diff(y[:, 0])) <= MAX_GAP)
        return y, covered

    arrays = {key: causal(series[key], 2) for key in POSITION_LIMITS}
    reported = causal(series['B_reported'], 2)
    commands = causal(targets, 4)
    checks = dict(held_contact=held_contact_verified,
                  raw_context=raw_context_verified,
                  constant_loaded_source=loaded_source_verified)
    observations = {}
    for key, x in arrays.items():
        y, covered = coverage(x, lo)
        observed_range = float(np.ptp(y[:, 1])) if len(y) else None
        checks[key+'_coverage'] = covered
        checks[key+'_range'] = bool(observed_range is not None
                                   and observed_range <= POSITION_LIMITS[key]+1e-12)
        observations[key] = dict(
            samples=len(y), range_rad=observed_range,
            range_limit_rad=POSITION_LIMITS[key],
            last_sample_to_zero_s=float(removal_time-x[-1, 0]))
    # Check every sampled position through removal, including the bridge after
    # the fixed hold endpoint. No new origin or fitted surface is introduced.
    for key, lower in [('native_B', native_B_lower), ('output_B', output_B_lower)]:
        y = arrays[key][arrays[key][:, 0] >= lo]
        checks[key+'_loaded_side'] = bool(len(y) and np.min(y[:, 1]) >= lower)
        if key == 'native_B':
            checks['native_B_penetration'] = bool(len(y) and np.max(y[:, 1])-FACE <= .05)

    tail, reported_covered = coverage(reported, removal_time-.1)
    checks['reported_tail_coverage'] = reported_covered
    fraction = float(np.mean(tail[:, 1] >= 4*TORQUE_BIN)) if len(tail) else 0.
    checks['reported_tail_load'] = fraction >= .9

    # End the model block at the latest timestamp bracketed by ALL three
    # causal inputs. Do not extrapolate position to zero or use post-zero data.
    end = float(min(arrays['native_B'][-1, 0], reported[-1, 0], commands[-1, 0]))
    checks['mean_load_endpoint_fresh'] = 0 < removal_time-end <= MAX_GAP
    try:
        mean = mean_load_assess(arrays['native_B'], reported, commands,
                               window=(end-.1, end), direction=1)
    except ValueError as error:
        mean = dict(mean_load_evidence_supported=False, reason=str(error))
    checks['mean_tail_load'] = bool(mean['mean_load_evidence_supported'])
    return dict(
        version='positive_loaded_contact_tail_v1', passed=all(checks.values()),
        checks=checks, observations=observations,
        hold_window=list(hold_window), removal_time=removal_time,
        reported_tail_fraction=fraction, mean_load=mean,
        mean_load_end_to_zero_s=removal_time-end,
        maximum_unobserved_endpoint_interval_s=MAX_GAP,
        uses_postzero_samples=False, extrapolates_to_zero=False,
        instantaneous_contact_continuity_proven=False,
        full_usability_qualified=False, historical_credit=0,
        hardware_admission=False)
