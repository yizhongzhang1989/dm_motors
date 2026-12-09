"""Wire contract for the fixed K20 B-native-damping experiment.

This checks command identity and per-axis velocity references. It does not
replace the independent native effort, feedback age, travel or STOP checks.
"""
import math


def derive(parameters):
    required = dict(known_free_slave_damping_enabled=True,
                    known_free_follower_enabled=True, stiffness=20.0,
                    local_damping=0.5, coupling_damping=0.25,
                    research_profile='surface_known_free_tunable_v1',
                    spring_high_frequency_ratio=1.0)
    if any(type(parameters.get(k)) is not type(v) or parameters[k] != v
           for k, v in required.items()):
        raise ValueError('Fixed known-free slave damping parameters differ')
    # This profile includes the existing 0.2 local-velocity filter split.
    base = parameters['local_damping'] + 2 * parameters['coupling_damping'] - .2
    result = {}
    for axis, extra in ((1, 0.), (2, .5)):
        kd = base + extra
        ratio = 2 * parameters['coupling_damping'] / kd
        requested = ratio * (.5 + 50 / 4095)
        result[axis] = dict(kd_requested=kd, kd_code=int(kd * 4095 / 5),
                            common_velocity_ratio=ratio,
                            requested_velocity_limit=requested,
                            decoded_velocity_limit=requested + 100 / 4095)
    return result


def requested_ok(axis, target, envelopes):
    e = envelopes[axis]
    return (target['kp'] == 0. and target['kd'] == e['kd_requested']
            and math.isfinite(target['velocity'])
            and abs(target['velocity']) <= e['requested_velocity_limit'] + 1e-10)


def require_wire(frame, envelopes):
    """Allow bounded encoded neutral or the selected axis's active gains.

    ENABLE/FD are left to the existing phase/stop proof. C is independently
    governed by its frozen complete-plan contract.
    """
    axis = frame['can_id']
    if axis not in (1, 2):
        return
    data = list(frame['data'][:8])
    if (frame['length'] != 8 or len(data) != 8
            or any(frame[k] for k in ('fd', 'error', 'extended', 'rtr'))):
        raise ValueError('Malformed A/B native frame')
    if data == [255] * 7 + [252] or data == [255] * 7 + [253]:
        return
    codes = ((data[0] << 8) | data[1], (data[2] << 4) | (data[3] >> 4),
             ((data[3] & 15) << 8) | data[4], (data[5] << 4) | (data[6] >> 4),
             ((data[6] & 15) << 8) | data[7])
    if codes == (32767, 2047, 0, 0, 2047):
        return
    # The bound broker has ff_residual_axis=1. For a submitted zero-FF
    # request it can select the adjacent upper code (+2.442 mNm) as well
    # as the floor code (-2.442 mNm). No other neutral field is broadened.
    # B has no such send-boundary correction and still requires the floor.
    if axis == 1 and codes == (32767, 2047, 0, 0, 2048):
        return
    e = envelopes[axis]
    velocity = codes[1] * 100 / 4095 - 50
    if (codes[2] != 0 or codes[3] != e['kd_code']
            or abs(velocity) > e['decoded_velocity_limit']):
        raise ValueError('A/B per-axis native gain or velocity differs: axis ' + str(axis))
