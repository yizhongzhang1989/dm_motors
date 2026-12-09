"""Selected C61 observer contract, with unchanged native gains and codec bounds."""
from relative_motion_selection_axis_gain_contract import derive as original_derive
from relative_motion_selection_axis_gain_contract import requested_ok, require_wire

SELECTOR = 'known_free_catchup_motion_limit_enabled'


def derive(parameters):
    if parameters.get(SELECTOR) is not True:
        raise ValueError('C61 observer requires explicit boolean catchup motion limit True')
    if parameters.get('known_free_relative_motion_selection_enabled') is not True:
        raise ValueError('Catchup motion limit requires complete C60 profile')
    return original_derive(parameters)
