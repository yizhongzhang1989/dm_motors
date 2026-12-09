import math
from selected_calibration import LOWER, UPPER, POSITION_BIN
from geometry_positive import finite
TRAVEL = LOCAL_TRAVEL = .60
PENETRATION_LIMIT = .05

def physical_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    if axis in (1, 3):
        return origin-LOCAL_TRAVEL, origin+LOCAL_TRAVEL
    return max(origin-LOCAL_TRAVEL, LOWER+.15), min(origin+LOCAL_TRAVEL, UPPER+PENETRATION_LIMIT)

def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Departure spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Departure speed exceeds .5rad/s')
    if axis == 2 and min(position-LOWER, UPPER-position) < .03 and abs(velocity) > .20:
        raise ValueError('B speed inside30mrad of either face exceeds .20rad/s')

def physical_entry(positions):
    """Frozen geometry for disabled recovery; need not still be at the face."""
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    bounds = {axis: physical_bounds(axis, value) for axis, value in positions.items()}
    for axis in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[axis][0] < bounds[axis][1] <= 12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    if not LOWER+.15+POSITION_BIN <= positions[2] <= UPPER+PENETRATION_LIMIT-POSITION_BIN:
        raise ValueError('B frozen geometry lacks original face/depth reserve')
    return dict(spatial_bounds=bounds, hardware_admission=False)
