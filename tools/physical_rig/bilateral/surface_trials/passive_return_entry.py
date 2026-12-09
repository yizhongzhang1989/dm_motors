"""Pose-local entry witness from an audited positive passive return.

No control coordinate, source trajectory or measured sample is changed.
Callers must pin the original profile, full raw/disabled/restore audits and
the derived reference, and prohibit intervening A/C actuation. This module
only checks the stated kinematic evidence and fresh disabled native state.
"""
import math
import numpy as np

BIN = 25 / 65535
EPS = 1e-12
VERSION = 'positive_passive_return_entry_v1'
PROFILE = 'fixed_passive_positive_direction26_v1'


class SampleSeparationError(ValueError):
    """Fresh disabled samples are individually valid but not time-aligned."""


def _code(q):
    code = round((q+12.5)*65535/25)
    decoded = code*25/65535-12.5
    if not 0 <= code <= 65535 or abs(q-decoded) > 8*max(math.ulp(q), math.ulp(decoded)):
        raise ValueError('Original compact-code native position required')
    return code


def native_state(fresh):
    """Validate individual observations; callers must also enforce coherence."""
    now = fresh['checked_at']
    if type(now) not in (int, float) or not math.isfinite(now):
        raise ValueError('Finite evidence time required')
    positions, stamps = {}, []
    for axis, port in [('1', '8081'), ('3', '8088')]:
        item = fresh['snapshot'][port]
        s = item['state']
        if not (item['connected'] and s['ready'] and s['status'] == s['phase'] == 0
                and s['feedback_fresh'] and s['absolute_position_valid']
                and not s['active_source'] and not s['target_active']
                and s['direction'] == 1 and s['software_offset'] == 0):
            raise ValueError('Fresh disabled original A/C coordinates required')
        values = (s['native_position'], s['feedback_receive_time'], item['state_time'], s['feedback_age'])
        if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
            raise ValueError('Finite original native state required')
        q, stamp, state_time, age = values
        if not (-12.5 <= q <= 12.5 and 0 <= now-stamp < .020
                and 0 <= now-state_time < .020 and 0 <= age < .020):
            raise ValueError('Native state outside coordinate/freshness domain')
        positions[axis] = q
        _code(q)
        stamps.append(stamp)
    separation = max(stamps)-min(stamps)
    codes = {axis: _code(q) for axis, q in positions.items()}
    return dict(at=now, native=positions, native_codes=codes, native_sum_codes=sum(codes.values()),
                native_sum=math.fsum(positions.values()),
                maximum_age=now-min(stamps), sample_separation=separation)


def frozen_state(fresh):
    state = native_state(fresh)
    if state['sample_separation'] > .005:
        raise SampleSeparationError('A/C sample separation exceeds 5ms')
    return state


def derive(a, c, *, go, profile, physical_verified, normal_restore_verified, final_fresh):
    if (profile != PROFILE or physical_verified is not True or normal_restore_verified is not True
            or type(go) not in (int, float) or not math.isfinite(go)):
        raise ValueError('Audited original positive passive profile and restore required')
    a, c = np.asarray(a, dtype=float), np.asarray(c, dtype=float)
    for x in (a, c):
        if (x.ndim != 2 or x.shape[1] != 2 or len(x) < 2 or not np.isfinite(x).all()
                or np.any(np.diff(x[:, 0]) <= 0) or np.any(abs(x[:, 1]) > 12.5)):
            raise ValueError('Finite ordered original native A/C observations required')
    windows = {}
    for name, lo, hi, c_direction in [('first', 3.5, 9.5, 1), ('return', 21., 25.5, -1)]:
        cs = c[(c[:, 0] >= go+lo) & (c[:, 0] <= go+hi)]
        if (len(cs) < 2 or cs[0, 0]-(go+lo) >= .020 or go+hi-cs[-1, 0] >= .020
                or np.max(np.diff(cs[:, 0])) >= .020):
            raise ValueError('Complete fixed C window required')
        ix = np.searchsorted(a[:, 0], cs[:, 0], side='right')-1
        if np.any(ix < 0):
            raise ValueError('Causal A coverage missing')
        av = a[ix]
        age = cs[:, 0]-av[:, 0]
        if np.any(age < 0) or np.max(age) > .005:
            raise ValueError('Causal A/C separation exceeds 5ms')
        da, dc = float(av[-1, 1]-av[0, 1]), float(cs[-1, 1]-cs[0, 1])
        requested = .02*(hi-lo)
        if not all(.8*requested <= movement <= 1.2*requested
                   for movement in (-c_direction*da, c_direction*dc)):
            raise ValueError('Opposing A/C motion does not cover the declared leg')
        if abs(da+dc) > 2*BIN+EPS:
            raise ValueError('Opposing net travel differs by more than two bins')
        sums = av[:, 1]+cs[:, 1]
        sum_codes = [_code(qa)+_code(qc) for qa, qc in zip(av[:, 1], cs[:, 1])]
        windows[name] = dict(window=[lo, hi], A_net=da, C_net=dc,
                             native_sum_interval=[float(min(sums)), float(max(sums))],
                             native_sum_code_interval=[min(sum_codes), max(sum_codes)],
                             maximum_A_age=float(max(age)), samples=len(cs))
    low, high = windows['return']['native_sum_interval']
    low_code, high_code = windows['return']['native_sum_code_interval']
    first_low_code = windows['first']['native_sum_code_interval'][0]
    if high_code-low_code > 4:
        raise ValueError('Return transfer sum exceeds four-bin range')
    if first_low_code-high_code <= 4:
        raise ValueError('Opposite directional populations are not resolved')
    final = frozen_state(final_fresh)
    if final['at'] < go+26 or not low_code-2 <= final['native_sum_codes'] <= high_code+2:
        raise ValueError('Final disabled state does not retain the witnessed return branch')
    return dict(version=VERSION, profile=profile, passed=True, go=go,
                windows=windows, frozen_at=final['at'], frozen_native=final['native'],
                frozen_native_codes=final['native_codes'], frozen_sum_codes=final['native_sum_codes'],
                frozen_sum=final['native_sum'], return_sum_interval=[low, high],
                no_control_coordinate_change=True, source_compensation=False,
                hardware_admission=False)


def check_entry(fresh, reference):
    if (reference['version'] != VERSION or reference['profile'] != PROFILE
            or reference['passed'] is not True
            or set(reference['frozen_native']) != {'1', '3'}):
        raise ValueError('Qualified pose-local return reference required')
    native = reference['frozen_native']
    if not all(type(q) in (int, float) and math.isfinite(q) for q in native.values()):
        raise ValueError('Finite frozen native reference required')
    total = math.fsum(native.values())
    if reference['frozen_sum'] != total:
        raise ValueError('Frozen native reference is inconsistent')
    codes = {axis: _code(q) for axis, q in native.items()}
    if reference['frozen_native_codes'] != codes or reference['frozen_sum_codes'] != sum(codes.values()):
        raise ValueError('Frozen native code reference is inconsistent')
    current = frozen_state(fresh)
    if current['at'] < reference['frozen_at']:
        raise ValueError('Current state precedes the frozen reference')
    if any(abs(current['native_codes'][axis]-code) > 2 for axis, code in codes.items()):
        raise ValueError('A/C pose changed after the passive return')
    if abs(current['native_sum_codes']-sum(codes.values())) > 2:
        raise ValueError('A/C sum changed after the passive return')
    return dict(passed=True, current=current, reference_sum=total,
                difference=current['native_sum']-total,
                difference_codes=current['native_sum_codes']-sum(codes.values()), source_compensation=False,
                hardware_admission=False)
