"""Selected C58 observer contract. Native gains and wire bounds are unchanged.

This selects a tested profile; it does not qualify control performance.
The node's optional/default-off selector is deliberately stricter here:
a C58 trial must explicitly select C58.
"""
from corroborated_motion_axis_gain_contract import derive as original_derive
from corroborated_motion_axis_gain_contract import requested_ok, require_wire

SELECTOR = 'known_free_filtered_motion_envelope_enabled'


def derive(parameters):
    if parameters.get(SELECTOR) is not True:
        raise ValueError('C58 observer requires explicit boolean filtered motion envelope True')
    if parameters.get('known_free_residual_motion_contraction_enabled') is not True:
        raise ValueError('Filtered motion envelope requires complete C54 profile')
    return original_derive(parameters)
