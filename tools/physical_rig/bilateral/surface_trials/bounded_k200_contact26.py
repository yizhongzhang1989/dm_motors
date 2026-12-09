"""One bounded C loading fixture for the causal K200 contact cycle.

Nominal geometry, D1638 damping and all score windows remain those of AB813.
The separate source projects positions onto its 0.65 Nm working envelope;
the independent 0.70 Nm guard and actual-motion qualification still apply.
This module neither moves hardware nor predicts mechanical settling.
"""
from positive_k200_causal_cycle26 import *
from positive_k200_causal_cycle26 import target_at as nominal_target, entry as nominal_entry

PROFILE_ID = 'positive_k200_bounded_p246_to_p82_d1638_cycle26_v1'
PROTOCOL = 'causal_positive_k200_bounded_complete26_v1'
FACE = 'positive_k200_bounded_complete26'
P_CODE = 246
GAIN_TRANSITION = (18., 18.5)


def gain_code(index):
    damping_code(index)
    if index <= 9000:
        return 246
    if index >= 9250:
        return 82
    return math.floor(246-164*smooth((index-9000)/250)+.5)


def target_at(index, anchor, clearance):
    result = nominal_target(index, anchor, clearance)
    result['kp'] = (gain_code(index)+.5)*500/4095
    return result


def entry(positions):
    result = nominal_entry(positions)
    result.update(profile_id=PROFILE_ID, protocol=PROTOCOL, release_face=FACE,
        source_gain_schedule=dict(loading_code=246, free_code=82,
                                  quintic_transition_s=list(GAIN_TRANSITION)),
        source_damping_codes=[1638], bounded_k200_contact=True,
        working_source_envelope_Nm=.65, independent_source_guard_Nm=.70)
    result.pop('source_position_gain_code')
    return result
