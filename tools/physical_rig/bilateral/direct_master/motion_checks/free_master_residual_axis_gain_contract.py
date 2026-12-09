"""Bind the selected small residual damper inside existing native envelopes."""
from free_slave_budget_axis_gain_contract import derive as budget_derive
from free_slave_budget_axis_gain_contract import requested_ok, require_wire


def derive(parameters):
    if parameters.get('known_free_master_residual_damping') != 0.1:
        raise ValueError('Explicit selected free-master residual damping 0.1 required')
    result = budget_derive(parameters)
    if result[1]['kd_requested'] < 0.1:
        raise ValueError('Residual damping exceeds existing master envelope')
    result[1]['free_master_residual_damping'] = 0.1
    return result
