"""Explicit free-B interval-envelope selector and bounded native D codes.

The live gain range is not a proof of the shaping policy. Exact actual replay
must verify every selected D/FF command; independent old effort guards remain.
"""
import math
from free_master_residual_axis_gain_contract import derive as original_derive
from free_master_residual_axis_gain_contract import requested_ok as original_requested
from free_master_residual_axis_gain_contract import require_wire as original_wire

def derive(parameters):
    required = dict(known_free_interval_envelope_enabled=True,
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
        raise ValueError('Explicit complete free-B interval-envelope profile required')
    if parameters.get('known_free_direct_leader_velocity_enabled', False) is not False:
        raise ValueError('Direct-reference candidate cannot be combined')
    original = dict(parameters)
    del original['known_free_interval_envelope_enabled']
    result = original_derive(original)
    result[2]['free_interval_envelope'] = True
    return result

def requested_ok(axis, target, envelopes):
    if axis != 2:
        return original_requested(axis, target, envelopes)
    e = envelopes[2]
    return (e.get('free_interval_envelope') is True and target['kp'] == 0.
            and math.isfinite(target['kd']) and 0. <= target['kd'] <= e['kd_requested']
            and math.isfinite(target['velocity'])
            and abs(target['velocity']) <= e['requested_velocity_limit'] + 1e-10)

def require_wire(frame, envelopes):
    if frame['can_id'] != 2:
        return original_wire(frame, envelopes)
    data = list(frame['data'][:8])
    if len(data) != 8 or data in ([255]*7+[252], [255]*7+[253]):
        return original_wire(frame, envelopes)
    code = (data[5] << 4) | (data[6] >> 4)
    if (envelopes[2].get('free_interval_envelope') is not True
            or not 0 <= code <= envelopes[2]['kd_code']):
        raise ValueError('B interval damping outside original upper bound')
    selected = dict(envelopes)
    selected[2] = dict(envelopes[2], kd_code=code)
    return original_wire(frame, selected)
