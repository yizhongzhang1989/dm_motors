"""Single loading plateau for independent withdrawal assessment; no motor I/O.

This describes a nominal input, not a measured contact or a hardware admission.
The caller must bind the current entry pose separately. Extra-load response is
outside this profile's scope and remains a separate test requirement.
"""
import math

POSITION_BIN = 25 / 65535
DURATION = 26.
P_CODE, D_CODE = 123, 1638
FIRST_EXTRA = SECOND_EXTRA = .035
LATE_EXTRA = 0.
WITHDRAW_START, WITHDRAW_EDGE, WITHDRAW_SPEED = 15.5, .5, .023076923076923075
STATIONARY_COMMAND_WINDOWS = ((6., 15.5),)
PLATEAU_WINDOWS = CONTACT_HOLD_WINDOWS = ((12., 15.),)
CONTACT_HOLD_WINDOW = (12., 15.)
MOTION_WINDOWS = ((21., 25.5, WITHDRAW_SPEED),)


def smooth(x):
    x = min(1., max(0., x))
    return x*x*x*(10.-15.*x+6.*x*x)


def integrated_edge(x):
    x = min(1., max(0., x))
    return x**4*(2.5-3.*x+x*x)


def displacement(t, clearance):
    if not math.isfinite(t) or not 0 <= t <= DURATION or not math.isfinite(clearance) or not 0 <= clearance <= .25:
        raise ValueError('Finite nominal time and clearance required; entry admission is separate')
    held = clearance + FIRST_EXTRA
    if t <= 6.:
        return -held*smooth((t-1.)/5.)
    if t <= WITHDRAW_START:
        return -held
    dt = t-WITHDRAW_START
    travel = WITHDRAW_EDGE*integrated_edge(dt/WITHDRAW_EDGE) if dt < WITHDRAW_EDGE else dt-WITHDRAW_EDGE/2
    return -held+WITHDRAW_SPEED*travel


def damping_code(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact 500 Hz index required')
    return D_CODE


def position_gain_code(index):
    damping_code(index)
    t = index/500.
    if t <= 9.:
        return 123
    if t <= 11.:
        return 123+round(16*smooth((t-9.)/2.))
    if t <= 15.5:
        return 139
    if t <= 17.5:
        return 139-round(16*smooth((t-15.5)/2.))
    return 123


def target_at(index, anchor, clearance):
    damping_code(index)
    if type(anchor) is not int or not 0 <= anchor < 65535:
        raise ValueError('Integer native anchor required')
    code = anchor+round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position headroom')
    return dict(mode=1, position=(code+.5)*POSITION_BIN-12.5, velocity=0.,
                kp=(position_gain_code(index)+.5)*500/4095,
                kd=(D_CODE+.5)*5/4095, torque=0.)
