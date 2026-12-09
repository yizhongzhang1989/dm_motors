"""Selected free-leader request/codec bounds; native effort guards stay separate."""
from tunable_free_axis_gain_contract import derive as original_derive
from known_free_axis_gain_contract import require_wire, requested_ok


def derive(parameters):
    if parameters.get('known_free_leader_velocity_enabled') is not True:
        raise ValueError('Explicit free leader selector required')
    result = original_derive(parameters)
    # The convex blend is between the old B reference and directed filtered A.
    # A feedback is still subject to the original .5 rad/s physical guard.
    bound = max(result[2]['requested_velocity_limit'], .5+50/4095)
    result[2].update(requested_velocity_limit=bound,
                     decoded_velocity_limit=bound+100/4095)
    return result
