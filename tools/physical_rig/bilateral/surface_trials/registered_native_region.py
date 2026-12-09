"""Offline loaded-region evidence in a fixed, independently registered MIT frame.

Driver register80 anchoring can change the fractional-code absolute offset on
restart. Compare received codes with the old reference expressed in that same
code frame, without fitting or translating the current trajectory. The caller
must audit the supplied source identities and raw packet joins independently.
This module neither changes live coordinates nor proves contact by itself.
"""
import copy
import math
from numbers import Real

import numpy as np


def _number(value):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError('Finite numeric registration required')
    return float(value)


def _source(record):
    source = record.get('source')
    if (not isinstance(source, dict) or not isinstance(source.get('path'), str)
            or not source['path'] or not isinstance(source.get('sha256'), str)
            or len(source['sha256']) != 64
            or any(c not in '0123456789abcdef' for c in source['sha256'])):
        raise ValueError('Audited registration source identity required')
    return copy.deepcopy(source)


def assess(samples, *, window, reference, epoch, required_gap=0.02):
    """Score time/code/software-absolute rows; reject ambiguous registration.

    Reference: axis, pmax, absolute_region, native_to_absolute_offset, source.
    Epoch: axis, pmax, register80, register80_rx, native_anchor_rx,
    native_anchor_code/status/velocity, source. The epoch anchor must be the
    independently audited first disabled feedback after its register80 read.
    A region crossing the compact-code wrap is deliberately unsupported.
    """
    if not isinstance(reference, dict) or not isinstance(epoch, dict):
        raise ValueError('Explicit reference and epoch registration required')
    try:
        ref_source, epoch_source = _source(reference), _source(epoch)
        axis = _number(reference['axis'])
        if axis != 2 or _number(epoch['axis']) != axis:
            raise ValueError('Matching physical B axis required')
        pmax = _number(reference['pmax'])
        if pmax <= 0 or _number(epoch['pmax']) != pmax:
            raise ValueError('Matching positive native position mapping required')
        step = 2 * pmax / 65535
        period = step * 65536
        offset = _number(reference['native_to_absolute_offset'])
        low, high = map(_number, reference['absolute_region'])
        begin, end = map(_number, window)
        gap = _number(required_gap)
        if not low < high or not begin < end or not 0 < gap <= 0.02:
            raise ValueError('Ordered region/window and original gap limit required')
        region = np.array([(low - offset + pmax) / step,
                           (high - offset + pmax) / step])
        if not np.isfinite(region).all() or not 0 <= region[0] < region[1] <= 65535:
            raise ValueError('Independent region crosses or leaves the compact-code frame')
        if region[1] - region[0] >= 32768:
            raise ValueError('Independent region cannot disambiguate a native wrap')
        code = _number(epoch['native_anchor_code'])
        status = _number(epoch['native_anchor_status'])
        velocity = _number(epoch['native_anchor_velocity'])
        register = _number(epoch['register80'])
        read_time = _number(epoch['register80_rx'])
        anchor_time = _number(epoch['native_anchor_rx'])
        if not 0 <= code <= 65535 or code != int(code):
            raise ValueError('Received integer native anchor code required')
        if status != 0 or abs(velocity) > 0.1:
            raise ValueError('Disabled stationary native anchor required')
        if not read_time < anchor_time < begin or anchor_time - read_time > gap:
            raise ValueError('Ordered recent register/feedback anchor before the window required')
        native_anchor = code * step - pmax
        epoch_offset = register - native_anchor
        if abs(math.remainder(epoch_offset, period)) > 0.01 + 0.1 * (anchor_time - read_time):
            raise ValueError('Register80 disagrees with the native startup anchor')
        if abs(epoch_offset - offset) >= period / 2:
            raise ValueError('Epoch and independent reference belong to different absolute turns')
    except (KeyError, TypeError, OverflowError) as error:
        raise ValueError('Complete finite reference and epoch registration required') from error

    data = np.asarray(samples, dtype=float)
    if (data.ndim != 2 or data.shape[1] != 3 or len(data) < 2
            or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0)):
        raise ValueError('Finite ordered time/native-code/software-absolute observations required')
    codes = data[:, 1]
    if np.any((codes < 0) | (codes > 65535) | (codes != np.floor(codes))):
        raise ValueError('Observations must contain received 16-bit integer codes')
    if np.ptp(codes) >= 32768 or np.any(np.abs(codes - np.mean(region)) >= 32768):
        raise ValueError('Observation window has an ambiguous compact-code wrap')
    if np.any(data[:, 0] <= anchor_time):
        raise ValueError('Observations precede their registered startup epoch')
    predicted = epoch_offset + codes * step - pmax
    # Eight floating-point ULPs cover arithmetic ordering only, not sensor error,
    # quantization, a half-code margin or an adjustable registration tolerance.
    arithmetic = 8 * math.ulp(max(1., float(np.max(np.abs(predicted)))))
    residual = float(np.max(np.abs(data[:, 2] - predicted)))
    if residual > arithmetic:
        raise ValueError('Software absolute observations do not match the fixed audited epoch')
    selected = data[(data[:, 0] >= begin) & (data[:, 0] <= end)]
    covered = bool(len(selected) >= 2 and selected[0, 0] - begin <= gap
                   and end - selected[-1, 0] <= gap
                   and np.max(np.diff(selected[:, 0])) <= gap)
    median = float(np.median(selected[:, 1])) if len(selected) else None
    inside = bool(median is not None and region[0] <= median <= region[1])
    legacy = bool(len(selected) and low <= np.median(selected[:, 2]) <= high)
    checks = dict(registered_native_B_coverage=covered, native_B_loaded_region=inside)
    return dict(checks=checks,registered_region_supported=all(checks.values()),
                window=[begin,end],samples=len(selected),native_median_code=median,
                reference_region_codes=region.tolist(),reference_absolute_region=[low,high],
                reference_epoch_offset=offset,current_epoch_offset=epoch_offset,
                maximum_absolute_mapping_residual=residual,arithmetic_tolerance=arithmetic,
                legacy_absolute_region_passed=legacy,reference_source=ref_source,
                epoch_source=epoch_source,hardware_admission=False,contact_proven=False,
                scope='Registered position-region evidence only; all held load, stationarity, '
                      'output, coverage and physical-frame association checks remain necessary.')


def combine(held, registered):
    """Retain an audited full held result and replace only its region check.

    Load/stationarity/output rules are computed by the original full evaluator.
    They cannot be rescued by successful coordinate registration.
    """
    if not isinstance(held, dict) or not isinstance(registered, dict):
        raise ValueError('Original held and registered-region assessments required')
    checks = held.get('checks')
    required = {'native_B_loaded_region', 'B_mean_load_evidence',
                'B_reported_sustained_load', 'output_B_loaded_region'}
    required.update(f'{channel}_{axis}_{kind}' for channel in ('native','output')
                    for axis in 'ABC' for kind in ('coverage','stationary'))
    if not isinstance(checks, dict) or not required.issubset(checks):
        raise ValueError('Complete original held assessment required')
    if any(type(value) is not bool for value in checks.values()):
        raise ValueError('Boolean held checks required')
    if (not isinstance(held.get('legacy'), dict)
            or held['legacy'].get('window') != registered.get('window')
            or registered.get('window') is None):
        raise ValueError('Registered and original held windows must match')
    if registered.get('contact_proven') is not False or registered.get('hardware_admission') is not False:
        raise ValueError('Registered region must not claim contact or admission')
    position = registered.get('checks')
    if (not isinstance(position, dict)
            or set(position) != {'native_B_loaded_region','registered_native_B_coverage'}
            or any(type(value) is not bool for value in position.values())):
        raise ValueError('Complete registered-region checks required')
    result = copy.deepcopy(checks)
    result.update(position)
    return dict(held_contact_evidence_supported=all(result.values()),checks=result,
                original_held=copy.deepcopy(held),registered_native=copy.deepcopy(registered),
                original_scores_preserved=True,hardware_admission=False,
                calibrated_contact_force=False,full_stiffness_qualification=False,
                goal_complete=False)
