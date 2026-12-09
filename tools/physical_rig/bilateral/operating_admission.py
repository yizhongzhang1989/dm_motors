#!/usr/bin/env python3
"""Immutable operating requests for the current bilateral controller.

Planning never initializes ROS or moves a motor. Runtime consumers validate the
same request before their existing live entry, STOP and restoration checks.
The parameter domain below is a software candidate until its operating workflow
has passed hardware qualification; it is not a stability certificate.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re


ROOT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
VERSION = 'current_e2_operating_parameters_v1'
CONTROLLER_SHA = 'e2adb7b3f694a62a44cdec11b44c24b898f8e628e8246a5740c7a473390280ce'
BASE = dict(path=str(ROOT/'session1590-unloaded-burden-and-damping001/parameters/baseline.json'),
            sha256='edf7444f00364c683fbbe66b6ac3adea2d1e44f29fd1d3b89f8b118adf7f7da2')
CONTROLLER = dict(path=str(ROOT/'session1764-bounded-inward-restoration001/candidate/build/bilateral_control_node'),
                  sha256=CONTROLLER_SHA)
SHAPE = dict(path=str(ROOT/'session1764-bounded-inward-restoration001/candidate/include/dm_motor_bilateral_control/overrun_range_shape.hpp'),
             sha256='cf33883eb87f3abea0192b4f878fd5a2c48b59bfa810c3b02718aaf651ab89cd')
VALIDATOR = dict(path=str(ROOT/'session1764-bounded-inward-restoration001/candidate/include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'),
                 sha256='aef11dac33518024cd2f3d4d037e4b956360dbd1e11260da4a7567644df69d59')
PROFILES = {
    'loaded-positive': ('positive_p82_load60_direct_held26_v1',),
    'contact-positive': ('positive_bounded_stationary_hold_p246_to_p82_d1638_cycle26_v1',),
    'contact-negative': ('causal_negative_p123_load25_free060_entry_sum_v1',),
    'unloaded': ('p82_d3_free_start_reverse26_v4', 'bounded_p246_to_p82_free_start_reverse26_v1'),
}
CHANGEABLE = frozenset(('stiffness', 'local_damping', 'coupling_damping',
                        'spring_high_frequency_ratio', 'spring_transition_time'))


def reference(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(item):
    if (type(item) is not dict or set(item) != {'path', 'sha256'}
            or type(item['path']) is not str or not Path(item['path']).is_absolute()
            or type(item['sha256']) is not str
            or not re.fullmatch('[0-9a-f]{64}', item['sha256'])):
        raise ValueError('Exact absolute immutable reference required')
    data = Path(item['path']).read_bytes()
    if hashlib.sha256(data).hexdigest() != item['sha256']:
        raise ValueError('Operating input changed: ' + item['path'])
    return data


def read(item):
    return json.loads(checked(item))


def number(value, label, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{label} must be finite in [{low}, {high}]')
    return float(value)


def settings(mode, stiffness, local_damping, coupling_damping):
    """Exact existing coefficient map, with an explicit operating restriction."""
    if mode not in PROFILES:
        raise ValueError('Select an explicit contact surface or guarded unloaded mode')
    k = number(stiffness, 'Nominal stiffness', 20., 1000.)
    local = number(local_damping, 'Local damping', .8, 1.5)
    coupling = number(coupling_damping, 'Coupling damping', .15, .35)
    if mode != 'unloaded' and coupling != .35:
        raise ValueError('Contact requires coupling damping 0.35; lower values have unresolved AB860 nearface overspeed')
    # These branches are the unchanged pinned overrun_range::high and tau.
    high = k if k <= 35. else 35. if k <= 100. else 35. + (k-100.)/10. if k <= 200. else 45. + (k-200.)/60. if k <= 500. else 50.
    tau = .5 + max(0., k-500.)/500.
    return dict(stiffness=k, local_damping=local, coupling_damping=coupling,
                spring_high_frequency_ratio=high/k, spring_transition_time=tau)


def parameters(mode, stiffness, local_damping, coupling_damping):
    selected = settings(mode, stiffness, local_damping, coupling_damping)
    for item in (SHAPE, VALIDATOR):
        checked(item)
    result = read(BASE)
    if len(result) != 59 or result['research_profile'] != 'surface_known_free_tunable_v1':
        raise ValueError('Exact current parameter template required')
    result.update(selected)
    return result


def write_new(path, value):
    with Path(path).open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')
    return reference(path)


def prepare(*, output, mode, task_id, stiffness, local_damping, coupling_damping):
    """Prepare data, not a physical admission. No arbitrary parameter overrides."""
    if type(task_id) is not str or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,40}', task_id):
        raise ValueError('One exact task identifier required')
    values = parameters(mode, stiffness, local_damping, coupling_damping)
    checked(CONTROLLER)
    output = Path(output).resolve()
    output.mkdir()  # Never reuse a previous attempt or silently create parents.
    parameter_ref = write_new(output/'PARAMETERS.json', values)
    contract = write_new(output/'OPERATING-PARAMETERS.json', dict(
        schema=1, version=VERSION, mode=mode, task_id=task_id,
        parameters=parameter_ref, settings={k:values[k] for k in sorted(CHANGEABLE)},
        base_parameters=BASE, controller=CONTROLLER, shape=SHAPE, validator=VALIDATOR,
        policy=reference(__file__), hardware_admission=False,
        physical_domain_qualified=False, qualification_required=True))
    return dict(parameters=parameter_ref, operating_parameters=contract,
                hardware_admission=False, nominal_stiffness=values['stiffness'],
                high_frequency_spring_gain=values['stiffness']*values['spring_high_frequency_ratio'],
                physical_domain_qualified=False)


def profile_parameters(profile):
    """Return a validated full parameter map, or None for an archived profile.

    The original source/geometry/role checks still run in the selected context.
    An operating request cannot relabel a contact source as an unloaded source.
    """
    provenance = profile.get('provenance', {})
    contract_ref = provenance.get('operating_parameters')
    if contract_ref is None:
        return None
    contract = read(contract_ref)
    expected_keys = {'schema', 'version', 'mode', 'task_id', 'parameters', 'settings',
                     'base_parameters', 'controller', 'shape', 'validator', 'policy',
                     'hardware_admission', 'physical_domain_qualified', 'qualification_required'}
    if (set(contract) != expected_keys or type(contract['schema']) is not int
            or contract['schema'] != 1 or contract['version'] != VERSION
            or type(contract['task_id']) is not str
            or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,40}', contract['task_id'])
            or contract['hardware_admission'] is not False
            or contract['physical_domain_qualified'] is not False
            or contract['qualification_required'] is not True):
        raise ValueError('Exact prospective operating request required; no transferred physical credit')
    if (contract['base_parameters'] != BASE or contract['controller'] != CONTROLLER
            or contract['shape'] != SHAPE or contract['validator'] != VALIDATOR
            or contract['policy']['sha256'] != reference(__file__)['sha256']):
        raise ValueError('Operating request selected another controller, base, shape or policy')
    for item in (contract['policy'], contract['controller']):
        checked(item)
    mode = contract['mode']
    if (mode not in PROFILES or profile.get('profile_id') not in PROFILES[mode]
            or profile.get('role') != 'active' or profile.get('task_id') != contract['task_id']
            or profile.get('parameter_reference') != contract['parameters']):
        raise ValueError('Operating mode, task, active source or parameter binding differs')
    if 'controller' in profile and profile['controller'] != CONTROLLER:
        raise ValueError('Operating profile must use the current e2 controller')
    knobs = contract['settings']
    if set(knobs) != CHANGEABLE:
        raise ValueError('Exact stiffness, damping and derived spring settings required')
    expected = parameters(mode, knobs['stiffness'], knobs['local_damping'], knobs['coupling_damping'])
    if knobs != {k:expected[k] for k in CHANGEABLE} or read(contract['parameters']) != expected:
        raise ValueError('Parameter content differs from the existing law or unchanged baseline')
    return expected


def validate_readback(profile, actual_parameters):
    expected = profile_parameters(profile)
    if expected is None:
        raise ValueError('A new operating task must bind its own operating request')
    if any(actual_parameters.get(k) != v for k, v in expected.items()):
        raise ValueError('Actual controller readback differs from the requested operating settings')
    return expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=tuple(PROFILES), required=True)
    parser.add_argument('--stiffness', type=float, required=True)
    parser.add_argument('--local-damping', type=float, required=True)
    parser.add_argument('--coupling-damping', type=float, required=True)
    parser.add_argument('--task', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = prepare(output=args.output, mode=args.mode, task_id=args.task,
                     stiffness=args.stiffness, local_damping=args.local_damping,
                     coupling_damping=args.coupling_damping)
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
