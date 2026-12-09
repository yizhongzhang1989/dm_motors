"""Native request firewall; exact feedback/state replay is an additional audit."""
import math
from feedback_pose_runtime_context import profile, BIN

_profile = profile()
ANCHOR = _profile['anchor']
PLAN_SHA = _profile['plan']['sha256']
C_RELEASE_DIRECTION = -1
original_C = _profile['original_native']['3']
POSITION_CODES = (math.ceil((original_C-.05+12.5)/BIN-.5),
                  math.floor((original_C+.05+12.5)/BIN-.5))


def encode(values):
    p, v, kp, kd, ff = values
    return (int((p+12.5)*65535/25), int((v+50)*4095/100), int(kp*4095/500),
            int(kd*4095/5), int((ff+10)*4095/20))


def target_at(index):
    if type(index) is not int or not 0 <= index <= 3500:
        raise ValueError('Finite pose plan index required')
    return dict(mode=1, position=-12.5+(ANCHOR+.5)*BIN, velocity=0.,
                kp=82.5*500/4095, kd=2457.5*5/4095, torque=0.)


def selected(index):
    t = target_at(index)
    return encode([t[k] for k in ('position', 'velocity', 'kp', 'kd', 'torque')])


def wire_allowed(codes, anchor):
    if (anchor != ANCHOR or not isinstance(codes, (list, tuple)) or len(codes) != 5
            or not all(type(c) is int for c in codes)):
        return False
    p, v, kp, kd, ff = codes
    # P and D are the same quintic scalar quantized independently. This
    # interval test permits exactly their shared rounding uncertainty.
    common = max(0., (kp-.5)/82, (kd-.5)/2457) <= min(1., (kp+.5)/82, (kd+.5)/2457)
    return (POSITION_CODES[0] <= p <= POSITION_CODES[1] and v == ff == 2047
            and 0 <= kp <= 82 and 0 <= kd <= 2457 and common)


def target_allowed(target, anchor):
    try:
        keys = ('position', 'velocity', 'kp', 'kd', 'torque')
        values = [target[k] for k in keys]
        if target['mode'] != 1 or not all(type(x) in (int, float) and math.isfinite(x) for x in values):
            return False
        codes = encode(values)
        return (wire_allowed(codes, anchor) and values[1] == values[4] == 0.
                and abs(values[0]-(-12.5+(codes[0]+.5)*BIN)) < 1e-10
                and values[2] == (codes[2]+.5)*500/4095 and values[3] == (codes[3]+.5)*5/4095)
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


def validate_plan(rows, baseline=None):
    if baseline not in (None, ANCHOR) or len(rows) != 3501:
        raise ValueError('Bound seven-second pose plan required')
    for i, row in enumerate(rows):
        if float(row['time']) != i/500. or float(row['axis']) != 3 or any(float(row[k]) != v for k, v in target_at(i).items() if k != 'mode'):
            raise ValueError('Pose placeholder plan changed')
    return dict(rows=3501, duration=7., anchor=ANCHOR, position_codes=POSITION_CODES, hardware_admission=False)
