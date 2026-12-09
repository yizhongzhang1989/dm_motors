"""Explicit free-B position80 admission with unchanged P/D/wire envelopes.

Position gain changes host feedforward, not native MIT P/D or velocity bounds.
Final sample-dependent effort still requires selected-core replay and live raw
guards. Preserve the old free40 validator for its historical/runtime users.
"""
from free_master_residual_axis_gain_contract import derive as original_derive
from free_master_residual_axis_gain_contract import requested_ok, require_wire


def derive(parameters):
    required = dict(known_free_tracking_gain=80., known_free_follower_enabled=True,
                    known_free_slave_damping_enabled=True,
                    known_free_leader_velocity_enabled=True,
                    known_free_rest_unloading_enabled=True,
                    known_free_master_zero_effort_enabled=True,
                    known_free_slave_effort_budget_enabled=True,
                    net_unloading_memory_enabled=True,
                    known_free_master_residual_damping=.1,
                    research_profile='surface_known_free_tunable_v1')
    if any(type(parameters.get(k)) is not type(v) or parameters[k] != v
           for k, v in required.items()):
        raise ValueError('Explicit complete free-position80 profile required')
    # Gain40 supplies the identical native envelope derivation, not a claim
    # that the actual controller ran with gain40. Real parameter readback is80.
    envelope_parameters = dict(parameters, known_free_tracking_gain=40.)
    return original_derive(envelope_parameters)
