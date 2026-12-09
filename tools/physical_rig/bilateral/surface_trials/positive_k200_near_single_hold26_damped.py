"""One fixed K200 contact hold followed by direct removal of the C input.

The endpoint is fixed. Actual terminal contact and recovery require raw proof.
This pure trajectory module grants no hardware admission.
"""
from positive_k20_near_two_hold26_damped import (
    LOWER, UPPER, POSITION_BIN, finite, smooth, physical_bounds,
    physical_sample, position_bounds, check_sample,
)

DURATION = 26.
TRAVEL = LOCAL_TRAVEL = .42
ENTRY_MIN, ENTRY_MAX = 0., .006
P_CODE, D_CODE = 82, 1638
PENETRATION_LIMIT = .05
PHASES = (0., 1., 9., 24., 26.)
PLATEAU_WINDOWS = ((24., 26.),)
MOTION_WINDOWS = ()
FACE = 'positive_contact_hold'
PROTOCOL = 'fixed_positive_k200_near_single_hold26_D2_v1'
C_RELEASE_DIRECTION = -1
NOMINAL_SPEED_MAX = 1.875 * (ENTRY_MAX + .040) / 8.


def displacement(t, clearance):
    if (not finite(t) or not 0 <= t <= DURATION or not finite(clearance)
            or not ENTRY_MIN-1e-12 <= clearance <= ENTRY_MAX+1e-12):
        raise ValueError('Finite26s and measured0..6mrad positive entry required')
    return -(clearance + .040) * smooth((t-1.)/8.)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor + round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    if set(positions) != {1, 2, 3} or not all(finite(v) for v in positions.values()):
        raise ValueError('Three finite current positions required')
    gap = UPPER - positions[2]
    end = displacement(DURATION, gap)
    bounds = {a: physical_bounds(a, q) for a, q in positions.items()}
    for a in (1, 3):
        if not -12.5+POSITION_BIN <= bounds[a][0] < bounds[a][1] <= 12.5-POSITION_BIN:
            raise ValueError('A/C native headroom unavailable')
    return dict(clearance=gap, upper_clearance=gap, duration=DURATION,
                spatial_bounds=bounds, commanded_C_extrema=[end, 0.],
                first_plateau=end, second_plateau=None,
                nominal_command_speed_max=1.875*(gap+.040)/8.,
                local_penetration_limit=PENETRATION_LIMIT, release_face=FACE,
                terminal_hold=[24., 26.], source_direction_C=-1,
                intended_loading_direction_A_B=1, contact_proven=False,
                registered_contact_start_required=True, free_proven=False, actual_motion_proven=False,
                target_excursion_is_not_actual_travel=True, hardware_admission=False)
