import math
from selected_calibration import LOWER, UPPER, POSITION_BIN
from geometry_positive import finite
from geometry_departure import physical_entry as old_physical_entry, physical_bounds as old_bounds
TRAVEL = LOCAL_TRAVEL = .4
RESERVE = .15

def physical_bounds(axis, origin):
    lo, hi = old_bounds(axis, origin)
    lo, hi = max(lo, origin-TRAVEL), min(hi, origin+TRAVEL)
    return (max(lo, LOWER+RESERVE), min(hi, UPPER-RESERVE)) if axis == 2 else (lo, hi)

def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not finite(position) or not lo <= position <= hi:
        raise ValueError('Mirrored free stroke spatial boundary exceeded')
    if not finite(velocity) or abs(velocity) > .5:
        raise ValueError('Original .5rad/s speed exceeded')

def physical_entry(positions):
    old_physical_entry(positions)
    if not LOWER+RESERVE+POSITION_BIN <= positions[2] <= UPPER-RESERVE-POSITION_BIN:
        raise ValueError('Free surface reserve unavailable')
    return dict(spatial_bounds={a:physical_bounds(a,p)for a,p in positions.items()},hardware_admission=False)
