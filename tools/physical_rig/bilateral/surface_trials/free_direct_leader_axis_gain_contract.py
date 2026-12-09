"""Explicit rest-blended direct Leader selector; native envelopes unchanged."""
from free_master_residual_axis_gain_contract import derive as original_derive
from free_master_residual_axis_gain_contract import requested_ok, require_wire


def derive(parameters):
    required = dict(known_free_direct_leader_velocity_enabled=True,
                    known_free_tracking_gain=40., known_free_follower_enabled=True,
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
        raise ValueError('Explicit complete rest-blended direct Leader profile required')
    original = dict(parameters)
    del original['known_free_direct_leader_velocity_enabled']
    return original_derive(original)
