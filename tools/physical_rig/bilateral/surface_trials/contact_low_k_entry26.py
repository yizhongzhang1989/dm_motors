"""Fixed low-K contact input with15/45mrad nominal loading beyond mapped face.

The second load allows for fixture compliance without changing the20cm travel,
5cm maximum penetration or20cm/s near-face B speed guards. No contact claim
follows from target displacement. Uses the existing26s source and two holds.
"""
from contact_slow_entry26 import (
    LOWER, UPPER, POSITION_BIN, DURATION, TRAVEL, PHASES, P_CODE, D_CODE,
    finite, smooth, position_bounds, check_sample,
)
from contact_slow_entry26 import entry as base_entry


def displacement(t, clearance):
    if not finite(t) or not 0 <= t <= 26. or not finite(clearance) or not .12 <= clearance <= .145:
        raise ValueError('Finite26s input and measured .12..145rad clearance required')
    first, second = clearance+.015, clearance+.045
    if t <= 13.: return first*smooth((t-1.)/12.)
    if t <= 17.: return first
    return first+(second-first)*smooth((t-17.)/4.)


def target_at(index, anchor, clearance):
    if type(index) is not int or not 0 <= index <= 13000 or type(anchor) is not int:
        raise ValueError('Exact26s/500Hz index and native anchor required')
    code = anchor+round(displacement(index/500., clearance)/POSITION_BIN)
    if not 0 <= code < 65535: raise ValueError('C native range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = base_entry(positions)
    clearance = result['clearance']
    result.update(commanded_C_extrema=[0., clearance+.045],
                  second_plateau=clearance+.045,
                  second_nominal_command_speed_max=1.875*.030/4.,
                  hardware_admission=False, contact_proven=False)
    if result['commanded_C_extrema'][1]+POSITION_BIN >= TRAVEL:
        raise ValueError('Commanded travel lacks encoder margin')
    return result
