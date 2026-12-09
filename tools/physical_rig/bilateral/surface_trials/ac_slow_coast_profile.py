"""Frozen native211 position-loading input for a separate stop diagnostic.

No additional A preload and no C force tone. This input is not a bilateral
controller or a qualification of surface contact, friction, or lightness.
"""
import math
from ac_balanced_frequency_profile import encode, raw_hex, index_required

ANCHOR, RATE = 54254, 500
A_END, C_END = 15750, 13000
A_D, A_BASE_FF = 409, 2049
C_P, C_D = 164, 82
BEGIN, ACCELERATION_TIME, SPEED = 23., .4, .02


def position_delta(index):
    index_required(3, index)
    elapsed = max(0., index / RATE - BEGIN)
    displacement = (.01 * (elapsed - .4 / math.pi * math.sin(math.pi * elapsed / .4))
                    if elapsed < ACCELERATION_TIME else SPEED * elapsed - .004)
    return -math.floor(displacement / (25 / 65535) + .5)


def codes_at(axis, index):
    index_required(axis, index)
    if axis == 1:
        return 32767, 2047, 0, A_D, A_BASE_FF
    return ANCHOR + position_delta(index), 2047, C_P, C_D, 2047


def target_at(axis, index):
    p, v, k, d, f = codes_at(axis, index)
    return dict(mode=1, position=0. if axis == 1 else (p + .5) * 25 / 65535 - 12.5,
                velocity=0., kp=0. if k == 0 else (k + .5) * 500 / 4095,
                kd=(d + .5) * 5 / 4095,
                torque=(f + .5) * 20 / 4095 - 10 if axis == 1 else 0.)


def validate_plan(rows, axis):
    index_required(axis, 0)
    end = A_END if axis == 1 else C_END
    if len(rows) != end + 1:
        raise ValueError('Missing or additional slow-coast knots')
    for i, row in enumerate(rows):
        expected = target_at(axis, i)
        if set(row) != {'time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque'}:
            raise ValueError('Unexpected plan fields')
        if str(row['axis']) != str(axis) or float(row['time']) != i / RATE:
            raise ValueError('Wrong axis or nonuniform time grid')
        if any(float(row[key]) != expected[key] for key in expected if key != 'mode'):
            raise ValueError('Plan differs from frozen slow-coast diagnostic')
        if encode(expected) != codes_at(axis, i):
            raise ValueError('MIT quantization differs from selected input')
    return dict(axis=axis, knots=len(rows), duration=end / RATE,
                first_codes=codes_at(axis, 0), final_codes=codes_at(axis, end))


def metadata():
    return dict(A_native_D_code=A_D, A_baseline_FF_code=A_BASE_FF,
                A_preload_increment_codes=0, C_native_P_code=C_P,
                C_native_D_code=C_D, C_FF_code=2047, C_anchor=ANCHOR,
                C_begin_s=BEGIN, C_acceleration_s=ACCELERATION_TIME,
                C_nominal_speed_rad_s=-SPEED, C_final_delta_codes=position_delta(C_END),
                C_requested_final_displacement_rad=-.056,
                scope='Position-loading stop diagnostic only; not hardware admission')
