"""Saved-audit A/B gain and velocity bounds for the existing tunable profile.

Legacy derivation is preserved; the explicit fixed own-lowpass selector uses native D=.8.
It does not change the separate .8 Nm, .5 rad/s, freshness or stopping checks.
"""
import math


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _derive_legacy(parameters):
    local = parameters['local_damping']
    coupling = parameters['coupling_damping']
    if not (finite_number(local) and finite_number(coupling)
            and .25 <= local <= 1.5 and 0 <= coupling <= .35):
        raise ValueError('Damping outside the existing tunable profile')
    kd = local + 2 * coupling
    ratio = 2 * coupling / kd
    requested = ratio * (.5 + 50 / 4095)
    return dict(kd_requested=kd, kd_code=int(kd * 4095 / 5),
                common_velocity_ratio=ratio,
                requested_velocity_limit=requested,
                decoded_velocity_limit=requested + 100 / 4095)



PROFILE = 'surface_k20_own_lowpass_damping_v1'
FIXED_LOW_PASS = dict(stiffness=20., local_damping=.5, coupling_damping=.25,
    control_mode='differential_torque', coupling_mode='bilateral', direction=1, rate=500.,
    nearest_feedforward=False, max_torque=0., motion_limits_enabled=False,
    friction_compensation_enabled=False, friction_compensation_fraction=0.,
    extra_viscous_a=0., extra_viscous_b=0., extra_viscous_velocity_limit=0.,
    spring_high_frequency_ratio=1., spring_transition_time=.5,
    spring_parallel_maxwell_stiffness=0., spring_parallel_maxwell_transition_time=.02,
    common_velocity_high_frequency_ratio=1., common_velocity_transition_time=.08)


def derive(parameters):
    if parameters.get('research_profile') != PROFILE:
        return _derive_legacy(parameters)
    for key, expected in FIXED_LOW_PASS.items():
        value = parameters.get(key)
        if isinstance(expected, bool):
            valid = value is expected
        elif isinstance(expected, str):
            valid = type(value) is str and value == expected
        else:
            valid = finite_number(value) and value == expected
        if not valid:
            raise ValueError('Fixed own-lowpass profile mismatch: '+key)
    # Keep nominal local B=.5 and coupling D=.25. The selected native part
    # is .8; the separately tested negative .2*LP30ms term completes DC damping.
    kd = parameters['local_damping']+2*parameters['coupling_damping']-.2
    ratio = 2*parameters['coupling_damping']/kd
    requested = ratio*(.5+50/4095)
    return dict(kd_requested=kd, kd_code=int(kd*4095/5),
        common_velocity_ratio=ratio, requested_velocity_limit=requested,
        decoded_velocity_limit=requested+100/4095)


def requested_velocity_ok(value, envelope):
    return (finite_number(value)
            and abs(value) <= envelope['requested_velocity_limit'] + 1e-10)


def active_wire_tuple_ok(codes, decoded, envelope):
    return (isinstance(codes, (tuple, list)) and len(codes) == 5
            and isinstance(decoded, (tuple, list)) and len(decoded) == 5
            and type(codes[2]) is int and codes[2] == 0
            and type(codes[3]) is int and codes[3] == envelope['kd_code']
            and finite_number(decoded[1])
            and abs(decoded[1]) <= envelope['decoded_velocity_limit'])
