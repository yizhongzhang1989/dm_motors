"""Pose witness after an audited directional passive return.

This establishes observed direction, resolved branches and retained final pose.
It does not establish a rigid, pose-invariant A/C transmission. Callers must
pin the profile, original raw/protocol/restore proofs and this reference, and
prohibit intervening A/C actuation before the next trial.
"""
import math
import numpy as np

from passive_return_entry import BIN, PROFILE, _code, frozen_state

VERSION = 'positive_directional_return_entry_v2'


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
        sums = av[:, 1]+cs[:, 1]
        codes = [_code(qa)+_code(qc) for qa, qc in zip(av[:, 1], cs[:, 1])]
        windows[name] = dict(window=[lo, hi], A_net=da, C_net=dc,
                             native_sum_interval=[float(min(sums)), float(max(sums))],
                             native_sum_code_interval=[min(codes), max(codes)],
                             net_sum_codes=codes[-1]-codes[0],
                             maximum_A_age=float(max(age)), samples=len(cs))
    low, high = windows['return']['native_sum_interval']
    low_code, high_code = windows['return']['native_sum_code_interval']
    first_low = windows['first']['native_sum_code_interval'][0]
    if first_low-high_code <= 4:
        raise ValueError('Opposite directional populations are not resolved')
    final = frozen_state(final_fresh)
    if final['at'] < go+26 or not low_code-2 <= final['native_sum_codes'] <= high_code+2:
        raise ValueError('Final disabled state does not retain the witnessed return branch')
    rigid = dict(opposing_net_within_two_codes=all(abs(v['net_sum_codes']) <= 2 for v in windows.values()),
                 return_range_within_four_codes=high_code-low_code <= 4)
    return dict(version=VERSION, profile=profile, passed=True, go=go,
                windows=windows, frozen_at=final['at'], frozen_native=final['native'],
                frozen_native_codes=final['native_codes'], frozen_sum_codes=final['native_sum_codes'],
                frozen_sum=final['native_sum'], return_sum_interval=[low, high],
                rigid_transfer_diagnostics=rigid, rigid_transfer_qualified=False,
                direction_and_final_pose_only=True, physical_stiffness_calibrated=False,
                no_control_coordinate_change=True, source_compensation=False,
                hardware_admission=False)


def check_entry(fresh, reference):
    if (reference['version'] != VERSION or reference['profile'] != PROFILE
            or reference['passed'] is not True or reference['direction_and_final_pose_only'] is not True
            or reference['rigid_transfer_qualified'] is not False
            or set(reference['frozen_native']) != {'1', '3'}):
        raise ValueError('Qualified directional return pose reference required')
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
                difference_codes=current['native_sum_codes']-sum(codes.values()),
                direction_and_final_pose_only=True, rigid_transfer_qualified=False,
                source_compensation=False, hardware_admission=False)
