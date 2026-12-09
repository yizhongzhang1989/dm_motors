"""C54 selector validation; original C52 gain and wire envelope stay unchanged.

This is a domain contract, not command-law or physical stability qualification.
"""
from outward_drive_axis_gain_contract import derive as original_derive
from outward_drive_axis_gain_contract import requested_ok, require_wire

SELECTOR = 'known_free_residual_motion_contraction_enabled'


def derive(parameters):
    enabled = parameters.get(SELECTOR, False)
    if type(enabled) is not bool:
        raise ValueError('Residual motion selector must be boolean')
    result = original_derive(parameters)
    if enabled and (parameters.get('known_nearface_outward_drive_contraction_enabled') is not True
                    or parameters.get('known_free_motion_lag_compensation_enabled') is not True):
        raise ValueError('Residual motion contraction requires complete C52 motion profile')
    return result
