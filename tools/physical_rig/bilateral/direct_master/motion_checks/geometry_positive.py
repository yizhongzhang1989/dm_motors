import math
from selected_calibration import LOWER, UPPER, POSITION_BIN
TRAVEL = LOCAL_TRAVEL = .4
PENETRATION_LIMIT, MIN_CLEARANCE = .05, .15

def finite(value):
    return type(value) in (float, int) and math.isfinite(value)

def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Known axis and finite origin required')
    if axis == 2:
        return max(origin-TRAVEL, LOWER+MIN_CLEARANCE), min(origin+TRAVEL, UPPER+PENETRATION_LIMIT)
    return origin-TRAVEL, origin+TRAVEL

def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Full-cycle spatial bound exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original speed bound exceeded')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('B near-face speed exceeds .20rad/s')

def physical_entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite absolute positions required')
    bounds = {a: physical_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('Native headroom unavailable')
    if not LOWER+MIN_CLEARANCE+POSITION_BIN <= positions[2] <= UPPER+PENETRATION_LIMIT-POSITION_BIN:
        raise ValueError('Physical face reserve or penetration boundary')
    return dict(spatial_bounds=bounds, hardware_admission=False)
