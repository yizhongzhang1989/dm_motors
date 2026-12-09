"""Offline candidate contract; deployment requires explicit binding and replay.

Retain the original A, neutral, frame and velocity checks. For active B, derive
the finite damping code interval from selected parameters and the fixed 0.4
transfer. A range check alone does not prove the causal gate: exact accepted
controller requests must also be reconciled with transmitted B frames.
"""
import math
from free_master_residual_axis_gain_contract import derive as original_derive
from free_master_residual_axis_gain_contract import requested_ok as original_requested
from free_master_residual_axis_gain_contract import require_wire as original_wire

TRANSFER = .4
KD_STEP = 5. / 4095.


def derive(parameters):
    if (parameters.get('known_free_rest_unloading_enabled') is not True
            or parameters.get('known_free_slave_effort_budget_enabled') is not True):
        raise ValueError('Original rest unloading and B effort budget required')
    result = original_derive(parameters)
    high = result[2]['kd_code']
    low = high - math.floor(TRANSFER / KD_STEP)
    if low < 0:
        raise ValueError('Insufficient native damping reserve')
    result[2] = dict(result[2], minimum_kd_code=low,
                     maximum_transfer=TRANSFER)
    return result


def requested_ok(axis, target, envelopes):
    if axis != 2 or original_requested(axis, target, envelopes):
        return original_requested(axis, target, envelopes)
    e = envelopes[2]
    kd = target['kd']
    if not math.isfinite(kd):
        return False
    code = math.floor(kd * 4095. / 5.)
    return (target['kp'] == 0.
            and e['minimum_kd_code'] <= code < e['kd_code']
            and kd == (code + .5) * KD_STEP
            and math.isfinite(target['velocity'])
            and abs(target['velocity']) <= e['requested_velocity_limit'] + 1e-10)


def require_wire(frame, envelopes):
    if frame['can_id'] != 2:
        return original_wire(frame, envelopes)
    data = list(frame['data'][:8])
    # Original implementation owns all control/neutral and malformed checks.
    if (len(data) != 8 or data in ([255]*7+[252], [255]*7+[253])
            or data == [127, 255, 127, 240, 0, 0, 7, 255]):
        return original_wire(frame, envelopes)
    code = (data[5] << 4) | (data[6] >> 4)
    if not envelopes[2]['minimum_kd_code'] <= code <= envelopes[2]['kd_code']:
        raise ValueError('B damping outside derived transfer interval')
    selected = dict(envelopes)
    selected[2] = dict(envelopes[2], kd_code=code)
    return original_wire(frame, selected)


def require_exact_b_frame(frame, expected_native):
    """Independent floor-code comparison to the accepted complete request.

    expected_native is already mapped to native p/v/ff coordinates; no fitted
    lag or nearest timestamp association is permitted by this function.
    """
    if frame['can_id'] != 2 or frame['length'] != 8 or any(
            frame[k] for k in ('fd', 'error', 'extended', 'rtr')):
        raise ValueError('Expected one standard B command frame')
    bounds = ((-12.5, 12.5, 65535), (-50., 50., 4095),
              (0., 500., 4095), (0., 5., 4095), (-10., 10., 4095))
    codes = []
    for key, (low, high, maximum) in zip(
            ('position', 'velocity', 'kp', 'kd', 'torque'), bounds):
        value = expected_native[key]
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError('Invalid expected native B request')
        codes.append(int((value-low)*maximum/(high-low)))
    p, v, kp, kd, ff = codes
    expected = [p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (kp >> 8),
                kp & 255, kd >> 4, ((kd & 15) << 4) | (ff >> 8), ff & 255]
    if list(frame['data'][:8]) != expected:
        raise ValueError('B frame differs from accepted exact candidate request')
