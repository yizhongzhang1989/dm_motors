"""Per-axis wire contract for the tunable free40/free60 + optional B damper profile.

The existing wire/neutral checks are reused with gains derived from the exact
selected parameters. This never replaces native force or feedback guards.
"""
import math
from known_free_axis_gain_contract import require_wire, requested_ok


def derive(parameters):
    required=dict(known_free_slave_damping_enabled=True,
                  known_free_follower_enabled=True,
                  research_profile='surface_known_free_tunable_v1')
    if any(type(parameters.get(k))is not type(v)or parameters[k]!=v for k,v in required.items()):
        raise ValueError('Tunable free40/extraB profile differs')
    gain = parameters.get('known_free_tracking_gain')
    if type(gain) is not float or gain not in (40., 60.):
        raise ValueError('Only selected free40 or free60 is allowed')
    response = parameters.get('known_free_tracking_response_enabled', False)
    if type(response) is not bool or (response and gain != 60.):
        raise ValueError('Free tracking response requires selected free60 and a boolean selector')
    motion_lag = parameters.get('known_free_motion_lag_compensation_enabled', False)
    if type(motion_lag) is not bool or (motion_lag and (not response or gain != 60.)):
        raise ValueError('Motion-lag compensation requires boolean selector and shaped free60')
    if gain == 60.:
        selected = dict(known_free_leader_velocity_enabled=True,
                        known_free_rest_unloading_enabled=True,
                        known_free_master_zero_effort_enabled=True,
                        known_free_slave_effort_budget_enabled=True,
                        known_free_slave_velocity_robust_enabled=True,
                        known_contact_compressive_reflection_enabled=True,
                        known_free_master_residual_damping=.1,
                        net_unloading_memory_enabled=True,
                        control_mode='differential_torque',
                        coupling_mode='bilateral', max_torque=0.)
        if any(type(parameters.get(k)) is not type(v) or parameters[k] != v
               for k, v in selected.items()):
            raise ValueError('Free60 requires the complete retained-native-D research profile')
    k,b,d=(parameters.get(n)for n in('stiffness','local_damping','coupling_damping'))
    if not(all(type(v)is float and math.isfinite(v)for v in(k,b,d))
           and 20.<=k<=1000. and .25<=b<=1.5 and 0.<=d<=.35):
        raise ValueError('K/local/coupling outside existing tunable domain')
    high=(k if k<=35. else 35. if k<=100. else 35.+(k-100.)/10. if k<=200.
          else 45.+(k-200.)/60. if k<=500. else 50.)
    if (parameters.get('spring_high_frequency_ratio')!=high/k or
        parameters.get('spring_transition_time')!=.5+max(0.,k-500.)/500.):
        raise ValueError('Selected continuous spring response differs')
    base=b+2*d-.2;result={}
    for axis,extra in((1,0.),(2,.5)):
        kd=base+extra;ratio=2*d/kd;requested=ratio*(.5+50/4095)
        result[axis]=dict(kd_requested=kd,kd_code=int(kd*4095/5),
            common_velocity_ratio=ratio,requested_velocity_limit=requested,
            decoded_velocity_limit=requested+100/4095)
    return result
