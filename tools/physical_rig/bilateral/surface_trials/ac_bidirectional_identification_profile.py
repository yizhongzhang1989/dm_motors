"""Finite A-held/C-damped bidirectional identification input, with no I/O.

This is a new, unqualified calibration proposal. It is not a bilateral
controller, a torque-neutral source action, or permission to move hardware.
The caller must bind a fresh A native-position anchor and qualify the entire
plant, runtime, simultaneous STOP and full disabled tail separately.
"""
import math

RATE, END = 500, 13000
A_P, A_D, A_FF = 164, 819, 2050
C_D, C_BASE_FF, C_AMPLITUDE = 2457, 2055, 61
POSITIVE_BEGIN, NEGATIVE_BEGIN = 11500, 12250
RAMP, HOLD = 150, 150
POSITION_BIN, TORQUE_BIN = 25 / 65535, 20 / 4095


def _validate(axis, index, anchor):
    if type(axis) is not int or axis not in (1, 3):
        raise ValueError('Only A and C are part of the identification input')
    if type(index) is not int or not 0 <= index <= END:
        raise ValueError('Finite 500 Hz grid from 0 through 26 seconds required')
    if type(anchor) is not int or not 525 <= anchor <= 65009:
        raise ValueError('A anchor must leave at least 0.2 rad inside the MIT domain')


def anchor_from_native(position):
    if type(position) not in (int, float) or not math.isfinite(position):
        raise ValueError('Fresh finite native A position required')
    anchor = math.floor((position + 12.5) / POSITION_BIN)
    _validate(1, 0, anchor)
    return anchor


def _pulse(index, begin):
    age = index - begin
    if age < 0 or age > 2 * RAMP + HOLD:
        return 0
    if age < RAMP:
        fraction = .5 * (1 - math.cos(math.pi * age / RAMP))
    elif age <= RAMP + HOLD:
        fraction = 1.
    else:
        fraction = .5 * (1 + math.cos(math.pi * (age - RAMP - HOLD) / RAMP))
    return math.floor(C_AMPLITUDE * fraction + .5)


def codes_at(axis, index, anchor):
    _validate(axis, index, anchor)
    if axis == 1:
        return anchor, 2047, A_P, A_D, A_FF
    delta = _pulse(index, POSITIVE_BEGIN) - _pulse(index, NEGATIVE_BEGIN)
    return 32767, 2047, 0, C_D, C_BASE_FF + delta


def target_at(axis, index, anchor):
    p, v, k, d, f = codes_at(axis, index, anchor)
    return dict(mode=1, position=(p + .5) * POSITION_BIN - 12.5 if k else 0.,
                velocity=0., kp=(k + .5) * 500 / 4095 if k else 0.,
                kd=(d + .5) * 5 / 4095, torque=(f + .5) * TORQUE_BIN - 10)


def metadata(anchor):
    _validate(1, 0, anchor)
    return dict(name='AC_bidirectional_AholdP164D819_CdampedD2457_F61_v2',
                rate=RATE, last_index=END, duration=END / RATE,
                A_anchor=anchor, A_P_code=A_P, A_D_code=A_D, A_FF_code=A_FF,
                C_P_code=0, C_D_code=C_D, C_baseline_FF_code=C_BASE_FF,
                C_force_delta_codes=C_AMPLITUDE,
                C_force_delta_Nm=C_AMPLITUDE * TORQUE_BIN,
                positive_interval_s=[23., 23.9], negative_interval_s=[24.5, 25.4],
                final_damped_rest_s=.6, requested_end='simultaneous A/C source STOP and FD',
                B='disabled throughout; no B command', hardware_admission=False,
                native_neutral_unchanged=True,
                scope='Calibration-only, finite signed torque input plus native damping. '
                      'Baseline FF compensates encoded v=0 bias algebraically, not measured '
                      'friction. Full native P+D+FF and whole STOP envelope remain unqualified.')
