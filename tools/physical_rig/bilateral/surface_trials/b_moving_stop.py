"""Fixed geometry and waveform for one B-only moving STOP diagnostic; no motor I/O."""
import math
from bilateral_free_disabled_recovery import BIN, B_FACES
LOWER, UPPER = B_FACES
TRAVEL = .015
REST_CODE, DRIVE_CODE = 2050, 1999
CONTRACT = dict(initial_hold=.2, drive_timeout=.14, maximum_duration=.34,
                rest_code=REST_CODE, drive_code=DRIVE_CODE, kd=1.,
                inward_trigger_rad=BIN, raw_velocity_trigger=-.10)
LIMITS = dict(travel=.015, outward_travel=.005, other_travel=.005,
              speed=.2, global_speed=.5, torque=.8, fresh=.020, delivery=.008,
              enable_deadline=.45, stop_fd=.020, stop_reply=.050)
def finite(v):
    return type(v) in (float, int) and math.isfinite(v)
def position_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    return ((max(origin-.015, LOWER+.05), min(origin+.005, UPPER-.15))
            if axis == 2 else (origin-.005, origin+.005))
def check_sample(axis, position, origin, velocity):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo < position < hi:
        raise ValueError('Moving STOP spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) >= .5:
        raise ValueError('Global moving STOP speed exceeded')
def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    clearance = positions[2]-LOWER
    if not .10 < clearance < .12 or UPPER-positions[2] <= .35:
        raise ValueError('Frozen moving STOP entry corridor required')
    bounds = {a: position_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5+BIN <= bounds[a][0] < bounds[a][1] <= 12.5-BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance, spatial_bounds=bounds,
                hardware_admission=False, contact_qualification=False)
def should_stop(delta, raw_velocity):
    if not finite(delta) or not finite(raw_velocity):
        raise ValueError('Finite raw trigger values required')
    return delta <= -BIN+1e-12 and raw_velocity <= -.10
class MovingStop:
    def __init__(self, start, origin):
        if not finite(start) or not finite(origin):
            raise ValueError('Finite start required')
        self.start, self.origin, self.previous = start, origin, None
    def update(self, t, position):
        if not finite(t) or not finite(position) or t < self.start:
            raise ValueError('Finite monotonic sample required')
        if self.previous is not None and not 0 <= t-self.previous <= .020:
            raise ValueError('Feedback gap exceeded')
        self.previous = t
        if not -.015 < position-self.origin < .005:
            raise ValueError('Motion left fixed bounds')
        elapsed = t-self.start
        if elapsed >= .34:
            raise RuntimeError('Moving STOP trigger absent within fixed 140ms drive')
        return 'hold' if elapsed < .2 else 'drive'
