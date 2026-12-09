"""Bound the explicit A effort taper; retain B and independent native guards."""
import math
from free_leader_axis_gain_contract import derive as leader_derive
from known_free_axis_gain_contract import require_wire as original_wire
from known_free_axis_gain_contract import requested_ok as original_requested


def derive(parameters):
    if parameters.get('known_free_master_zero_effort_enabled') is not True:
        raise ValueError('Explicit fixed free-master selector required')
    result = leader_derive(parameters)
    result[1]['free_master_effort_taper'] = True
    return result


def requested_ok(axis, target, envelopes):
    if axis != 1:
        return original_requested(axis, target, envelopes)
    e = envelopes[1]
    return (e.get('free_master_effort_taper') is True and target['kp'] == 0.
            and math.isfinite(target['kd']) and 0. <= target['kd'] <= e['kd_requested']
            and math.isfinite(target['velocity'])
            and abs(target['velocity']) <= e['requested_velocity_limit'] + 1e-10)


def require_wire(frame, envelopes):
    if frame['can_id'] != 1:
        return original_wire(frame, envelopes)
    data = list(frame['data'][:8])
    if len(data) != 8:
        return original_wire(frame, envelopes)  # Original malformed-frame rejection.
    if data in ([255]*7+[252], [255]*7+[253]):
        return original_wire(frame, envelopes)
    code = (data[5] << 4) | (data[6] >> 4)
    if (envelopes[1].get('free_master_effort_taper') is not True
            or not 0 <= code <= envelopes[1]['kd_code']):
        raise ValueError('A tapered damping outside selected native range')
    # Preserve original flags, P0, bounded velocity and neutral alias checks.
    selected = dict(envelopes)
    selected[1] = dict(envelopes[1], kd_code=code)
    return original_wire(frame, selected)
