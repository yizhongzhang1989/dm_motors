"""Fixed K200 local-high damping wire gains for one contact comparison.

Existing wire/neutral/velocity checks are reused with independently derived
symmetric gains. No physical qualification or actuation permission.
"""
from known_free_axis_gain_contract import require_wire, requested_ok


def derive(parameters):
    expected = dict(known_free_slave_damping_enabled=False,
                    known_free_tracking_gain=20., known_free_follower_enabled=True,
                    stiffness=200., local_damping=1.0, coupling_damping=.25,
                    spring_high_frequency_ratio=.225, spring_transition_time=.5,
                    research_profile='surface_known_free_tunable_v1')
    if any(type(parameters.get(k)) is not type(v) or parameters[k] != v
           for k, v in expected.items()):
        raise ValueError('Approach requires the fixed K200 local-high setting')
    kd = parameters['local_damping']+2*parameters['coupling_damping']-.2
    ratio = 2*parameters['coupling_damping']/kd
    requested = ratio*(.5+50/4095)
    return {a:dict(kd_requested=kd, kd_code=int(kd*4095/5), common_velocity_ratio=ratio,
                   requested_velocity_limit=requested, decoded_velocity_limit=requested+100/4095)
            for a in (1,2)}
