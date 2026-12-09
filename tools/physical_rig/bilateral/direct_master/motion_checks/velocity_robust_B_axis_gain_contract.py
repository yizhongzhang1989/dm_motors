"""Select the qualified robust-B native damping envelope explicitly.

This checks the output domain, not the shaping equation or closed-loop
stability. Independent raw effort, speed, travel, identity and STOP proofs
remain mandatory. Default-off and A use the previous contract unchanged.
"""
import math
from free_master_residual_axis_gain_contract import derive as original_derive
from free_master_residual_axis_gain_contract import requested_ok as original_requested
from free_master_residual_axis_gain_contract import require_wire as original_wire

SELECTOR = 'known_free_slave_velocity_robust_enabled'


def derive(parameters):
    enabled = parameters.get(SELECTOR, False)
    if type(enabled) is not bool:
        raise ValueError('Velocity-robust B selector must be boolean')
    result = original_derive(parameters)
    if not enabled:
        return result
    required = dict(known_free_follower_enabled=True,
                    known_free_slave_damping_enabled=True,
                    known_free_leader_velocity_enabled=True,
                    known_free_master_zero_effort_enabled=True,
                    known_free_slave_effort_budget_enabled=True,
                    research_profile='surface_known_free_tunable_v1',
                    control_mode='differential_torque',
                    coupling_mode='bilateral', max_torque=0.0)
    if any(type(parameters.get(k)) is not type(v) or parameters[k] != v
           for k, v in required.items()):
        raise ValueError('Velocity-robust B requires the selected bilateral budget profile')
    # Recovery scales the nominal damping down; shaping only decreases its
    # encoded code and requests the centre of the selected codec cell.
    # The centre may exceed the unencoded nominal value while encoding to
    # exactly the same allowed code. Do not compare it only to nominal Kd.
    e = result[2]
    e.update(velocity_robust_B=True,
             robust_requested_kd_max=max(e['kd_requested'],
                                         (e['kd_code'] + .5) * (5. / 4095.)))
    return result


def requested_ok(axis, target, envelopes):
    if axis != 2 or envelopes[2].get('velocity_robust_B') is not True:
        return original_requested(axis, target, envelopes)
    e = envelopes[2]
    kd = target['kd']
    return (target['kp'] == 0. and math.isfinite(kd)
            and 0. <= kd <= e['robust_requested_kd_max']
            and int(kd * 4095. / 5.) <= e['kd_code']
            and math.isfinite(target['velocity'])
            and abs(target['velocity']) <= e['requested_velocity_limit'] + 1e-10)


def require_wire(frame, envelopes):
    if frame['can_id'] != 2 or envelopes[2].get('velocity_robust_B') is not True:
        return original_wire(frame, envelopes)
    data = list(frame['data'][:8])
    if len(data) != 8 or data in ([255] * 7 + [252], [255] * 7 + [253]):
        return original_wire(frame, envelopes)
    code = (data[5] << 4) | (data[6] >> 4)
    if not 0 <= code <= envelopes[2]['kd_code']:
        raise ValueError('B robust damping outside selected native range')
    # Reuse the original format, P0, neutral and velocity checks verbatim.
    selected = dict(envelopes)
    selected[2] = dict(envelopes[2], kd_code=code)
    return original_wire(frame, selected)
