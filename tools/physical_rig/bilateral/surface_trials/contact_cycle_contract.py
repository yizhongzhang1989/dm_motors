"""Check contact-cycle measurement semantics without importing hardware helpers.

This check does not admit motion. The caller must separately bind the current
positions, source, executable identities, supervision and disabled recovery.
"""
import math


def check(plan, parameters, geometry):
    errors = []

    def require(condition, message):
        if not condition:
            errors.append(message)

    require(plan.get('parameters') == parameters, 'measurement parameters differ from actual parameters')
    require(plan.get('kind') == 'positive_contact_cycle', 'incorrect task kind')
    schedule = plan.get('implemented_K_schedule', {})
    expected = {
        'requested_K': parameters['stiffness'],
        'nominal_static_small_signal_K': parameters['stiffness'],
        'nominal_high_frequency_K': parameters['stiffness'] * parameters['spring_high_frequency_ratio'],
        'transition_time': parameters['spring_transition_time'],
    }
    for key, value in expected.items():
        observed = schedule.get(key)
        require(isinstance(observed, (int, float)) and not isinstance(observed, bool)
                and math.isfinite(observed) and math.isclose(observed, value, rel_tol=0., abs_tol=1e-12),
                f'implemented_K_schedule.{key} differs from actual parameters')
    require(plan.get('fixed_input_duration') == geometry['duration'], 'input duration differs from geometry')
    require(plan.get('load_windows') == geometry['load_windows'], 'load windows differ from geometry')
    require(plan.get('geometry') == geometry['source'], 'geometry identity differs')
    require(plan.get('contact_envelope') == geometry['envelope'], 'contact envelope differs from geometry')
    require(plan.get('moving_release', {}).get('directions') == geometry['release_directions'],
            'moving release directions differ from geometry')
    require(plan.get('normal_release_observation') == 5., 'normal release observation must remain 5 seconds')
    require(plan.get('loading', {}).get('physical_port_stiffness_qualified_by_two_levels') is False,
            'two levels cannot certify physical port stiffness')
    require(plan.get('hardware_admission') is False, 'measurement plan cannot admit hardware')
    require(plan.get('stiffness_qualification') is False, 'measurement plan cannot prequalify stiffness')
    if errors:
        raise ValueError('; '.join(errors))
    return {'passed': True, 'parameters_checked': len(parameters), 'hardware_admission': False}
