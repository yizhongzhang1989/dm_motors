"""Immutable task data for the retained finite operating workflow.

Counts and route reservations belong to a prepared request, not Python source.
This module does not grant hardware admission or choose new motion primitives.
"""
from pathlib import Path
import json
import math

ROUTE_NAMES = (
    'initial_positive_egress', 'positive_reentries', 'positive_loaded_egress',
    'positive_mid_outward200', 'cross_surface', 'negative_reentries',
    'negative_short_reentry', 'negative_outward_reentry', 'positive_return',
    'held_inward24', 'held_outward24', 'positive_bridge_only',
)
GROUP_CATEGORY = {'cross_prefix': 'cross_surface', 'cross_near': 'cross_surface'}
FAMILIES = {'contact-negative': 'negative', 'contact-positive': 'positive',
            'loaded-positive': 'direct_held'}


def integer(value, name, minimum=0, maximum=None):
    if (type(value) is not int or value < minimum
            or maximum is not None and value > maximum):
        raise ValueError('Invalid integer: ' + name)
    return value


def validate(spec):
    if (spec.get('schema') != 1 or type(spec.get('schema')) is not int
            or spec.get('kind') != 'current_finite_sequence_spec_v1'
            or spec.get('automatic_retry') is not False
            or spec.get('hardware_admission') is not False):
        raise ValueError('An immutable preparation specification is required')
    for key in ('initial_physical_invocations', 'initial_candidate_attempts'):
        integer(spec[key], key)
    for key in ('first_B_trial', 'next_AB_trial'):
        integer(spec[key], key, 1)
    request = spec['request']
    if (request['index'] != 1 or type(request['index']) is not int
            or request['mode'] not in FAMILIES
            or request['family'] != FAMILIES[request['mode']]
            or request['trial'] != 'AB' + str(spec['next_AB_trial'])):
        raise ValueError('One exact next main request and family required')
    start = spec['phase_start']
    if not all(type(spec[k]) in (int, float) and math.isfinite(spec[k])
               for k in ('phase_start', 'phase_deadline', 'preparation_deadline')):
        raise ValueError('Finite original phase clock required')
    if (spec['phase_deadline'] != start + 5400
            or spec['preparation_deadline'] != start + 3600):
        raise ValueError('Original preparation and cleanup budgets required')
    routes, counts = spec['routes'], spec['route_counts']
    if type(routes) is not list or len(routes) > 2 or len(set(routes)) != len(routes):
        raise ValueError('One declared route or the original cross-prefix/near chain required')
    if len(routes) == 2 and routes != ['cross_prefix', 'cross_near']:
        raise ValueError('Only the existing two-part cross chain may be composed')
    if type(counts) is not dict or set(counts) != set(routes):
        raise ValueError('Each route requires its exact predicted operation count')
    caps = dict.fromkeys(ROUTE_NAMES, 0)
    for group in routes:
        category = GROUP_CATEGORY.get(group, group)
        if category not in caps:
            raise ValueError('Unknown retained route: ' + group)
        count = integer(counts[group], group, 1, 16)
        if group in ('negative_reentries', 'cross_near', 'initial_positive_egress'):
            if count != 2:
                raise ValueError('Original two-stage route required')
        elif group not in ('cross_prefix', 'positive_return') and count != 1:
            raise ValueError('Original one-stage route required')
        caps[category] += count
    b_calls = sum(counts.values())
    limits = dict(physical=b_calls + 1, B=b_calls, AB=1, AC=0,
                  core=b_calls + 2, controller=1, paired32=2 * (b_calls + 1),
                  private=0, binary=0)
    for name in ('resource_caps', 'route_caps'):
        if type(spec[name]) is not dict:
            raise ValueError('Exact integer reservation maps required')
        for key, value in spec[name].items():
            integer(value, name + ':' + key)
    if spec['resource_caps'] != limits or spec['route_caps'] != caps:
        raise ValueError('Reservations must be derived exactly from the declared route')
    return spec


def load(directory):
    return validate(json.loads((Path(directory) / 'SEQUENCE-SPEC.json').read_text()))


def match_state(spec, state):
    validate(spec)
    if (state['physical_parent_invocations'] != spec['initial_physical_invocations']
            or state['physical_motion_invocations'] != spec['initial_physical_invocations']
            or state['candidate_physical_attempts'] != spec['initial_candidate_attempts']
            or state['next_B_trial'] != spec['first_B_trial']
            or state['next_AB_trial'] != spec['next_AB_trial']
            or state['current_controller_candidate'] != spec['controller']
            or any(state['current_' + key] != spec['initial_' + key]
                   for key in ('binding', 'wrapper', 'environment', 'preparation', 'hardware'))):
        raise ValueError('Current identities or counters differ from preparation')
    if not all(state[k] is True for k in
               ('all_axes_disabled', 'normal_restoration_complete', 'current_ordinary_core_restored')):
        raise ValueError('Completed disabled ordinary restoration required')
