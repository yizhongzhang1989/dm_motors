"""Prospective full-range research settings; no ROS, deployment or motor I/O.

This candidate uses free40 with the optional extra-B damper over the existing range.
Software acceptance of these values is not physical qualification.
"""
import math

K_VALUES = (20., 50., 75., 100., 200., 300., 500., 750., 1000.)
DAMPING = {
    'baseline': (.5, .25),
    'local_high': (1., .25),
    'coupling_high': (.5, .35),
}
FIXED = dict(research_profile='surface_known_free_tunable_v1',
             known_free_follower_enabled=True, known_free_tracking_gain=40.,
             known_free_slave_damping_enabled=True)


def settings(stiffness, damping='baseline'):
    if (type(stiffness) not in (int, float) or not math.isfinite(stiffness)
            or float(stiffness) not in K_VALUES or damping not in DAMPING):
        raise ValueError('One declared stiffness and damping setting is required')
    k = float(stiffness)
    high = (k if k <= 35 else 35. if k <= 100 else
            35.+(k-100)/10 if k <= 200 else 45.+(k-200)/60 if k <= 500 else 50.)
    local, coupling = DAMPING[damping]
    return dict(stiffness=k, local_damping=local, coupling_damping=coupling,
                spring_high_frequency_ratio=high/k,
                spring_transition_time=.5+max(0., k-500.)/500.)


def describe(stiffness, damping='baseline'):
    p = settings(stiffness, damping)
    k, ratio, tau = (p[n] for n in ('stiffness', 'spring_high_frequency_ratio', 'spring_transition_time'))
    response = {}
    for hz in (.1, .5, 1.):
        z = 2*math.pi*hz*tau
        gain = k*(ratio+(1-ratio)/complex(1., z))
        response[str(hz)] = dict(magnitude=abs(gain), phase_rad=math.atan2(gain.imag, gain.real))
    native_d = p['local_damping']+2*p['coupling_damping']-.2
    return dict(parameters={**FIXED, **p}, native_kd_requested_AB=[native_d, native_d+.5],
                native_kd_code_AB=[int(native_d*4095/5), int((native_d+.5)*4095/5)],
                unsaturated_software_response=response,
                software_static_slope=k, software_high_frequency_slope=k*ratio,
                software_limit_Nm=.64, software_force_law='.64*tanh(unlimited_spring/.64)',
                physical_qualification=False, hardware_admission=False)
