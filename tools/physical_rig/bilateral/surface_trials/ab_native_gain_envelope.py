"""Saved-audit A/B gain and velocity bounds for the existing tunable profile.

This derives the selected native Kd and common-velocity ratio from B and D.
It does not change the separate .8 Nm, .5 rad/s, freshness or stopping checks.
"""
import math


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def derive(parameters):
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
