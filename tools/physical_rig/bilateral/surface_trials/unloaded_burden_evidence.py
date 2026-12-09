"""Offline matched unloaded-burden evaluation; never admits hardware motion.

Native samples: [GO-relative time, registered position, velocity, reported
torque, maximum temperature]. Output samples: [GO-relative time, position].
A effort trace: [time, estimate, lower, upper, resisting upper estimate].
Provenance and hardware protocol checks are supplied separately and required.
Command estimates bound encoded values and feedback quantization, not unknown
motor calibration, friction or dynamics between feedback observations.
"""
import math
import numpy as np
from free_burden_start_reverse26 import (
    BURDEN_WINDOWS, PRECONDITION_WINDOWS, PROFILE_ID, LOWER, UPPER, RESERVE,
    displacement,
)

POSITION_BIN, VELOCITY_BIN, TORQUE_BIN = 25/65535, 100/4095, 20/4095
TWO_RUN_TORQUE_ALLOWANCE = 2*TORQUE_BIN
REQUIRED_EVIDENCE = ('raw_audit', 'source_tuples', 'registered_epoch',
                     'independent_output_lineage', 'normal_stop_and_restore',
                     'controller_replay_or_passive_firewall', 'following_or_passive_stationarity')


def window(data, begin, end, columns):
    x = np.asarray(data, dtype=float)
    if (x.ndim != 2 or x.shape[1] != columns or len(x) < 2
            or not np.isfinite(x).all() or np.any(np.diff(x[:, 0]) <= 0)
            or not math.isfinite(begin) or not math.isfinite(end) or begin >= end):
        raise ValueError('Finite, ordered, complete original samples required')
    left = np.searchsorted(x[:, 0], begin, side='right')-1
    right = np.searchsorted(x[:, 0], end, side='left')
    if not 0 <= left < right < len(x):
        raise ValueError('Both original endpoint brackets required')
    part = x[left:right+1]
    if np.max(np.diff(part[:, 0])) >= .020:
        raise ValueError('Original feedback gaps must be below20ms')
    ts = np.r_[begin, part[(part[:, 0] > begin) & (part[:, 0] < end), 0], end]
    return np.column_stack((ts, *[np.interp(ts, part[:, 0], part[:, k])
                                  for k in range(1, columns)]))


def reported_metrics(samples, begin, end, direction):
    x = window(samples, begin, end, 5)
    tau, dt = x[:, 3], end-begin
    work = (tau[:-1]+tau[1:])*.5*np.diff(x[:, 1])
    return dict(mean_drive_Nm=float(direction*np.trapz(tau, x[:, 0])/dt),
                mean_absolute_Nm=float(np.trapz(abs(tau), x[:, 0])/dt),
                peak_absolute_Nm=float(max(abs(tau))),
                signed_incremental_work_J=float(np.sum(work)),
                absolute_incremental_work_J=float(np.sum(abs(work))),
                native_position_extrema=[float(min(x[:, 1])), float(max(x[:, 1]))],
                complete_original_knots=len(x))


def output_coverage(data, begin, end):
    x = np.asarray(data, dtype=float)
    # This independent corroboration retains the existing eight observations
    # in EVERY100ms bin. Native position/torque windows separately retain both
    # endpoint brackets and20ms coverage. Do not silently add those native
    # interpolation requirements to intermittent output81 sessions.
    if (x.ndim != 2 or x.shape[1] != 2 or len(x) < 2
            or not np.isfinite(x).all() or np.any(np.diff(x[:, 0]) <= 0)):
        raise ValueError('Finite ordered independent output observations required')
    n = round((end-begin)/.1)
    if n < 1 or abs(n*.1-(end-begin)) > 1e-8:
        raise ValueError('Whole fixed100ms observation bins required')
    counts = [int(np.sum((x[:, 0] >= begin+i*.1) &
                         (x[:, 0] < begin+(i+1)*.1))) for i in range(n)]
    return dict(passed=min(counts) >= 8, samples_per100ms=counts,
                requirement='Existing independent-output eight samples in every100ms bin')


def settled_position(samples, begin, end):
    """Operational settled position; no sub-resolution zero-speed claim.

    Preserve the full velocity distribution as diagnostics. A single native
    velocity-bin peak veto also rejected independently confirmed disabled
    tails with only one position-bin span. Actual raw speed protection remains
    part of the required physical audit.
    """
    x = window(samples, begin, end, 5)
    span = float(np.ptp(x[:, 1]))
    return dict(passed=span <= 2*POSITION_BIN, position_range_rad=span,
                position_range_limit_rad=2*POSITION_BIN,
                reported_speed_peak_rad_s=float(np.max(abs(x[:, 2]))),
                reported_speed_median_rad_s=float(np.median(x[:, 2])),
                reported_speed_p95_rad_s=float(np.percentile(abs(x[:, 2]), 95)),
                window=[begin, end], actual_zero_velocity_claimed=False)


def compare_window(active, passive, *, begin, end, direction, stroke,
                   kind, matching_assess):
    """One fixed full window, also usable for descriptive saved-data checks."""
    if kind not in ('startup', 'steady', 'stop_and_reverse') or direction not in (-1, 1):
        raise ValueError('Declared burden phase and direction required')
    if not math.isfinite(stroke) or stroke < 8*POSITION_BIN:
        raise ValueError('Requested motion must resolve at least eight position bins')
    matching, observations, resolved = {}, {}, {}
    for axis in (1, 3):
        matching[str(axis)] = matching_assess(
            np.asarray(active['samples'][axis])[:, [0, 1, 4]],
            np.asarray(passive['samples'][axis])[:, [0, 1, 4]],
            begin=begin, end=end, direction=direction if axis == 3 else -direction,
            requested_stroke_rad=stroke, protocol_verified=True)
        observations[str(axis)] = {
            role: output_coverage(capture['output'][axis], begin, end)
            for role, capture in (('active', active), ('passive', passive))}
        resolved[str(axis)] = {}
        for role, capture in (('active', active), ('passive', passive)):
            x = window(capture['samples'][axis], begin, end, 5)
            travel = (direction if axis == 3 else -direction)*(x[-1, 1]-x[0, 1])
            resolved[str(axis)][role] = dict(actual_signed_travel_rad=float(travel),
                                            required_resolution_rad=8*POSITION_BIN,
                                            passed=bool(travel >= 8*POSITION_BIN))
    metrics = {role: reported_metrics(capture['samples'][3], begin, end, direction)
               for role, capture in (('active', active), ('passive', passive))}
    metric = 'mean_drive_Nm' if kind == 'steady' else 'peak_absolute_Nm'
    increment = metrics['active'][metric]-metrics['passive'][metric]
    upper = increment+TWO_RUN_TORQUE_ALLOWANCE
    limit = .05 if kind == 'steady' else .10
    effort = window(active['a_effort'], begin, end, 5)
    if np.any(effort[:, 2] > effort[:, 3]) or np.any(effort[:, 4] < 0):
        raise ValueError('Invalid command effort interval')
    a_mean = float(np.trapz(effort[:, 4], effort[:, 0])/(end-begin))
    a_peak = float(max(effort[:, 4]))
    a_metric, a_limit = (a_mean, .03) if kind == 'steady' else (a_peak, .10)
    eligible = (all(x['passed'] for x in matching.values()) and
                all(x['passed'] for sides in observations.values() for x in sides.values()) and
                all(x['passed'] for sides in resolved.values() for x in sides.values()))
    numeric = bool(upper <= limit and a_metric <= a_limit)
    return dict(window=[begin, end], kind=kind, direction_C=direction,
                requested_stroke_rad=stroke, matching=matching,
                output_coverage=observations, actual_motion_resolution=resolved, C_reported=metrics,
                C_increment_Nm=increment, C_increment_with_quantization_Nm=upper,
                C_increment_limit_Nm=limit,
                two_run_torque_quantization_allowance_Nm=TWO_RUN_TORQUE_ALLOWANCE,
                A_resisting_estimate_mean_upper_Nm=a_mean,
                A_resisting_estimate_peak_upper_Nm=a_peak, A_limit_Nm=a_limit,
                A_command_estimate_extrema_Nm=[float(min(effort[:, 2])), float(max(effort[:, 3]))],
                matching_eligible=eligible, numeric_passed=numeric,
                passed=bool(eligible and numeric), calibrated_hand_force=False)


def assess_pair(active, passive, *, matching_assess):
    if active.get('id') == passive.get('id') or not all(isinstance(x.get('id'), str) and x['id'] for x in (active, passive)):
        raise ValueError('Two distinct capture identities required')
    eligibility = {}; preconditions = {}
    for role, capture in (('active', active), ('passive', passive)):
        digest = capture.get('capture_sha256')
        if (not isinstance(digest, str) or len(digest) != 64
                or any(c not in '0123456789abcdef' for c in digest)
                or not math.isfinite(capture.get('go_monotonic', float('nan')))):
            raise ValueError('Original capture hash and actual GO required')
        proof = capture.get('evidence', {})
        eligibility[role] = (capture.get('profile_id') == PROFILE_ID and
                             all(proof.get(k) is True for k in REQUIRED_EVIDENCE))
        if set(capture['samples']) != {1, 2, 3} or set(capture['output']) != {1, 3}:
            raise ValueError('All native axes and independent A/C output required')
        whole = {a: window(v, 0., 26., 5) for a, v in capture['samples'].items()}
        # A labelled free phase cannot override the actual whole-trace geometry.
        eligibility[role+'_free'] = bool(np.all((whole[2][:, 1] >= LOWER+RESERVE) &
                                                (whole[2][:, 1] <= UPPER-RESERVE)))
        rests = []
        for begin, end in PRECONDITION_WINDOWS:
            for axis in (1, 3):
                rests.append(dict(axis=axis, **settled_position(capture['samples'][axis], begin, end)))
        preconditions[role] = rests
        eligibility[role+'_unloaded_rest_before_start_and_reverse'] = all(r['passed'] for r in rests)
    windows = []
    for kind, begin, end, direction in BURDEN_WINDOWS:
        stroke = abs(displacement(end, .3)-displacement(begin, .3))
        windows.append(compare_window(active, passive, begin=begin, end=end,
                       direction=direction, stroke=stroke, kind=kind,
                       matching_assess=matching_assess))
    passed = all(eligibility.values()) and all(x['passed'] for x in windows)
    return dict(active_id=active['id'], passive_id=passive['id'],
                capture_sha256=[active['capture_sha256'], passive['capture_sha256']],
                actual_go=[active['go_monotonic'], passive['go_monotonic']],
                active_parameters=active.get('parameters'),
                profile_id=PROFILE_ID, eligibility=eligibility, preconditions=preconditions, windows=windows,
                passed=bool(passed), complete_pair=True,
                lightness_qualified=False, calibrated_hand_force=False,
                scope='One matched operational burden pair; three independent pairs required. No total uncertainty or subjective comfort claim.')


def assess_cohort(pairs, *, expected_active_parameters):
    if len(pairs) != 3:
        raise ValueError('Exactly three prospectively planned independent pairs required')
    names = [p[k] for p in pairs for k in ('active_id', 'passive_id')]
    if len(set(names)) != 6:
        raise ValueError('Reused captures are not independent repeats')
    hashes = [v for p in pairs for v in p['capture_sha256']]
    starts = [v for p in pairs for v in p['actual_go']]
    if len(set(hashes)) != 6 or len(set(starts)) != 6:
        raise ValueError('Renaming the same raw capture or GO does not create independent evidence')
    if not isinstance(expected_active_parameters, dict) or not all(
            math.isfinite(expected_active_parameters.get(k, float('nan')))
            for k in ('stiffness', 'local_damping', 'coupling_damping')):
        raise ValueError('Exact expected physical parameters required')
    eligible = all(p.get('complete_pair') is True and p.get('profile_id') == PROFILE_ID
                   and p.get('active_parameters') == expected_active_parameters for p in pairs)
    return dict(passed=bool(eligible and all(p['passed'] for p in pairs)),
                independent_pairs=3, capture_ids=names, same_parameters=eligible,
                operational_burden_qualified=bool(eligible and all(p['passed'] for p in pairs)),
                calibrated_hand_force=False, subjective_comfort_qualified=False,
                full_usability_qualified=False, hardware_admission=False)


def command_effort_trace(wire, *, go, axis=1):
    """Retain every A TX and RX event, using the preceding actual command.

    Wire rows are normalized dictionaries: kind TX/RX, id, ns, data (hex).
    Decode the exact transmitted gains; a zero Kp code is known zero, not an
    unknown gain cell. Retain one complete feedback cell in each direction and
    the existing .5rad/s positional age allowance. This is a sampled estimate.
    """
    if axis != 1 or not math.isfinite(go):
        raise ValueError('Current A proxy and finite GO required')
    events = sorted(wire, key=lambda x: (x['ns'], 0 if x['kind'] == 'TX' else 1))
    latest, command, command_ns = None, None, None
    result = []
    for row in events:
        data = bytes.fromhex(row['data'])
        if len(data) != 8:
            raise ValueError('Exact raw frame required')
        changed = False
        if row['kind'] == 'TX' and row['id'] == axis:
            if data == bytes([255]*7+[253]):
                command = None
                continue
            if data == bytes([255]*7+[252]):
                continue
            codes = (int.from_bytes(data[:2], 'big'), (data[2]<<4)|(data[3]>>4),
                     ((data[3]&15)<<8)|data[4], (data[5]<<4)|(data[6]>>4),
                     ((data[6]&15)<<8)|data[7])
            command = (codes[0]*POSITION_BIN-12.5, codes[1]*VELOCITY_BIN-50,
                       codes[2]*500/4095, codes[3]*5/4095, codes[4]*TORQUE_BIN-10)
            command_ns = row['ns']
            changed = True
        elif row['kind'] == 'RX' and row['id'] == 0 and data[0]&15 == axis:
            if data[1] == 0 and data[2] in (51, 85, 170):
                continue
            if data[0]>>4 != 1:
                command = None
                continue
            latest = (row['ns'], int.from_bytes(data[1:3], 'big')*POSITION_BIN-12.5,
                      ((data[3]<<4)|(data[4]>>4))*VELOCITY_BIN-50)
            changed = True
        if not changed or latest is None or command is None:
            continue
        age = (row['ns']-latest[0])*1e-9
        if not 0 <= age < .020 or not 0 <= (row['ns']-command_ns)*1e-9 < .030:
            raise ValueError('Stale raw feedback or command in effort trace')
        p, v, kp, kd, ff = command
        q, velocity = latest[1:]
        center = kp*(p-q)+kd*(v-velocity)+ff
        error = kp*(POSITION_BIN+.5*age)+kd*VELOCITY_BIN
        lower = math.nextafter(center-error, -math.inf)
        upper = math.nextafter(center+error, math.inf)
        if velocity-VELOCITY_BIN > 0:
            resisting = max(0., -lower)
        elif velocity+VELOCITY_BIN < 0:
            resisting = max(0., upper)
        else:
            resisting = max(abs(lower), abs(upper))
        t = row['ns']*1e-9-go
        if result and t == result[-1][0]:
            # Simultaneous raw events retain their union, including any peak.
            lower, upper = min(lower, result[-1][2]), max(upper, result[-1][3])
            resisting = max(resisting, result[-1][4])
            result[-1] = [t, center, lower, upper, resisting]
        else:
            result.append([t, center, lower, upper, resisting])
    if not result:
        raise ValueError('No active raw A command/feedback pairs')
    return np.asarray(result)
