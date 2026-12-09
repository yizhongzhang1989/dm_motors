"""Geometry for a single B-only outward recovery from the .10..12rad corridor.

The .015rad drive objective and .12..145rad completed corridor are distinct
from emergency stopping travel. A/C remain disabled within5mrad. No motor I/O.
"""
import math
from bilateral_free_disabled_recovery import BIN, B_FACES

TRAVEL = .20
LOWER, UPPER = B_FACES


def finite(v):
    return type(v) in (int, float) and math.isfinite(v)


def position_bounds(axis, origin):
    if type(axis) is not int or axis not in (1, 2, 3) or not finite(origin):
        raise ValueError('Finite origin and known axis required')
    if axis != 2:
        return origin-.005, origin+.005
    return max(origin-.005, LOWER+.05), min(origin+TRAVEL, UPPER-.15)


def check_sample(axis, position, origin, velocity):
    lo, hi = position_bounds(axis, origin)
    if not finite(position) or not lo < position < hi:
        raise ValueError('Outward recovery spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) >= .5:
        raise ValueError('Outward recovery speed exceeds bound')


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    clearance = positions[2]-LOWER
    if not .10 < clearance < .12 or UPPER-positions[2] <= .35:
        raise ValueError('Original recovery entry corridor required')
    bounds = {a: position_bounds(a, p) for a, p in positions.items()}
    for a in (1, 3):
        if not -12.5+BIN <= bounds[a][0] < bounds[a][1] <= 12.5-BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=clearance, spatial_bounds=bounds, progress_rad=.015,
                hardware_admission=False, contact_qualification=False)


def completed(position):
    if not finite(position) or not .12+2*BIN <= position-LOWER <= .145-2*BIN:
        raise ValueError('Completed position outside entry corridor with2BIN margin')
    return position-LOWER
