"""Selected C60 observer contract with unchanged native gains and wire bounds."""
from filtered_motion_envelope_axis_gain_contract import derive as original_derive
from filtered_motion_envelope_axis_gain_contract import requested_ok, require_wire

SELECTOR = 'known_free_relative_motion_selection_enabled'


def derive(parameters):
    if parameters.get(SELECTOR) is not True:
        raise ValueError('C60 observer requires explicit boolean relative motion selection True')
    if (parameters.get('known_free_filtered_motion_envelope_enabled') is not True or
            parameters.get('known_free_corroborated_master_motion_enabled') is not True):
        raise ValueError('Relative motion selection requires complete C58 profile')
    return original_derive(parameters)
