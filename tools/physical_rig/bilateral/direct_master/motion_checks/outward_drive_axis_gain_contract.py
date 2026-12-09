"""C52 selector validation; the existing native output envelope is unchanged.

This checks parameters and wire domain only. Exact contraction/effort checks,
raw speed/travel/age guards and independent STOP proofs remain separate.
"""
from velocity_robust_B_axis_gain_contract import derive as original_derive
from velocity_robust_B_axis_gain_contract import requested_ok, require_wire

SELECTOR = 'known_nearface_outward_drive_contraction_enabled'


def derive(parameters):
    enabled = parameters.get(SELECTOR, False)
    if type(enabled) is not bool:
        raise ValueError('Outward-drive selector must be boolean')
    result = original_derive(parameters)
    if not enabled:
        return result
    required = dict(known_free_follower_enabled=True,
                    known_free_slave_damping_enabled=True,
                    known_free_leader_velocity_enabled=True,
                    known_free_master_zero_effort_enabled=True,
                    known_free_slave_effort_budget_enabled=True,
                    known_free_slave_velocity_robust_enabled=True,
                    known_contact_compressive_reflection_enabled=True,
                    known_free_tracking_response_enabled=True,
                    known_free_motion_lag_compensation_enabled=True,
                    known_free_rest_unloading_enabled=True,
                    known_free_tracking_gain=60.0,
                    known_free_master_residual_damping=0.1,
                    net_unloading_memory_enabled=True,
                    research_profile='surface_known_free_tunable_v1',
                    control_mode='differential_torque',
                    coupling_mode='bilateral', max_torque=0.0, rate=500.0)
    if any(type(parameters.get(k)) is not type(v) or parameters[k] != v
           for k, v in required.items()):
        raise ValueError('Outward-drive requires complete C41 retained-D profile')
    return result
