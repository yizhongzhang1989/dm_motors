"""C-only preparation travel limits, separate from all burden measurement windows."""
import math
from feedback_pose_runtime_context import profile, BIN, PROFILE_ID
from free_burden_start_reverse26 import LOWER, UPPER
from feedback_pose_envelope import target_at as _target_at

PROTOCOL = PROFILE_ID
FACE = PROFILE_ID
DURATION = 7.
P_CODE, D_CODE = 82, 2457
ENTRY_ANCHOR = profile()['anchor']
C_RELEASE_DIRECTION = -1
BURDEN_WINDOWS = ()
RESERVE = .15
TRAVEL = .02


def physical_bounds(axis, origin):
    if axis not in (1, 2, 3) or type(origin) not in (float, int) or not math.isfinite(origin):
        raise ValueError('Three finite pose entry coordinates required')
    radius = 2*BIN if axis == 2 else .02
    return origin-radius, origin+radius


def physical_sample(axis, position, origin, velocity):
    lo, hi = physical_bounds(axis, origin)
    if not math.isfinite(position) or not lo-1e-12 <= position <= hi+1e-12 or not math.isfinite(velocity) or abs(velocity) > .5:
        raise ValueError('Pose measured speed/travel exceeded')
    if axis == 2 and not LOWER+RESERVE <= position <= UPPER-RESERVE:
        raise ValueError('Stationary B surface reserve missing')


def entry(positions):
    if set(positions) != {1, 2, 3}:
        raise ValueError('All three actual entry axes required')
    for a, p in positions.items():
        physical_sample(a, p, p, 0.)
    if not LOWER+RESERVE+2*BIN <= positions[2] <= UPPER-RESERVE-2*BIN:
        raise ValueError('B disabled travel reserve missing')
    return dict(profile_id=PROFILE_ID, duration=7., clearance=UPPER-positions[2],
                spatial_bounds={a: physical_bounds(a, p) for a, p in positions.items()},
                A_B_disabled_required=True, hardware_admission=False)


def target_at(index, anchor, clearance=None):
    if anchor != ENTRY_ANCHOR:
        raise ValueError('Pose native C anchor changed')
    return _target_at(index)


position_bounds = physical_bounds
check_sample = physical_sample
physical_entry = entry
