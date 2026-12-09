"""C56 selector validation; the existing C54 gain and wire envelope is retained.

This contract checks the command domain, not the control law or physical stability.
"""
from residual_motion_axis_gain_contract import derive as original_derive
from residual_motion_axis_gain_contract import requested_ok, require_wire

SELECTOR = 'known_free_corroborated_master_motion_enabled'


def derive(parameters):
    enabled = parameters.get(SELECTOR, False)
    if type(enabled) is not bool:
        raise ValueError('Corroborated master motion selector must be boolean')
    result = original_derive(parameters)
    if enabled and parameters.get('known_free_residual_motion_contraction_enabled') is not True:
        raise ValueError('Corroborated master motion requires the complete C54 profile')
    return result
