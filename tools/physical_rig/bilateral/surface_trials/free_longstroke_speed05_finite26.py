"""Prospective faster loader input with the same finite travel; no motor I/O.

AC056 showed comparable delayed A motion with A/B electrically disabled.
This profile tests input delivery at higher speed without changing AB gains,
loader gains, travel, live effort limits, or the 26-second withdrawal endpoint.
It does not establish achieved A/B speed or authorize hardware execution.
"""
import free_longstroke_finite26 as baseline
from free_speed_sweep import leg_position, integrated_edge, finite, POSITION_BIN

DURATION = 26.
P_CODE, D_CODE = 82, 1638
LOWER, UPPER, RESERVE = baseline.LOWER, baseline.UPPER, baseline.RESERVE
FIRST_START, FIRST_DURATION, RATE = 1., 2.35, .05
SECOND_START, EDGE = 22.275, .25
PROTOCOL = 'fixed_free_longstroke_speed05_finite26_v1'
FACE = 'free_longstroke_speed05_finite26'
PHASES = (0., 1., 1.25, 3.1, 3.35, SECOND_START, 22.525, 26.)
PLATEAU_WINDOWS = ((7., 10.), (12., 15.))
MOTION_WINDOWS = ((1.5, 3., .05), (22.8, 25.5, -.05))
SETTLED_MOTION_WINDOWS = ((2.3, 3., .05), (24., 25.5, -.05))
C_RELEASE_DIRECTION = 1
NOMINAL_SPEED_MAX = RATE
physical_bounds = baseline.physical_bounds
position_bounds = physical_bounds
physical_sample = baseline.physical_sample
check_sample = physical_sample
physical_entry = baseline.physical_entry
damping_code = baseline.damping_code


def displacement(t, clearance=None):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite faster longstroke input')
    first = -leg_position(t - FIRST_START, FIRST_DURATION, RATE)
    elapsed = max(0., t - SECOND_START)
    second = RATE * (EDGE * integrated_edge(elapsed / EDGE)
                     if elapsed < EDGE else elapsed - EDGE / 2.)
    return first + second


def target_at(index, anchor, clearance=None):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native C anchor required')
    code = anchor + round(displacement(index / 500.) / POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5 + (code + .5) * POSITION_BIN,
                velocity=0., kp=(P_CODE + .5) * 500 / 4095,
                kd=(D_CODE + .5) * 5 / 4095, torque=0.)


def entry(positions):
    result = baseline.entry(positions)
    result.update(nominal_command_speed_max=RATE, release_face=FACE,
                  hardware_admission=False)
    return result
