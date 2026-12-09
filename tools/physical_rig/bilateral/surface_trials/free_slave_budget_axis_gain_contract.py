"""Bind the explicit B effort selector; retain native P/D and hard wire guards.

The final sample-relative budget is checked by exact selected-core replay.
It does not replace independent raw 0.8 effort admission.
"""
from free_master_axis_gain_contract import derive as master_derive
from free_master_axis_gain_contract import requested_ok, require_wire


def derive(parameters):
    if parameters.get('known_free_slave_effort_budget_enabled') is not True:
        raise ValueError('Explicit fixed free-slave effort budget required')
    result = master_derive(parameters)
    result[2]['free_slave_effort_budget'] = True
    return result
