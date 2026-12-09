#!/usr/bin/env python3
"""Prepare parameters for the controller selected by the current rig status.

This command writes a new immutable request. It does not initialize ROS, apply
parameters, enable a motor, or launch a trial. Start/STOP and operating duration
qualification are separate from this parameter preparation entry.
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import re


STATUS = Path(__file__).resolve().parents[3] / 'docs/bilateral-current-status.json'
MODES = ('contact-positive', 'contact-negative', 'loaded-positive', 'unloaded')


def reference(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(item):
    if (type(item) is not dict or set(item) != {'path', 'sha256'}
            or type(item['path']) is not str or not Path(item['path']).is_absolute()
            or type(item['sha256']) is not str
            or not re.fullmatch('[0-9a-f]{64}', item['sha256'])):
        raise ValueError('An exact absolute file reference is required')
    path = Path(item['path'])
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != item['sha256']:
        raise ValueError('Selected file changed: ' + str(path))
    return data


def read(item):
    return json.loads(checked(item))


def selection(state_reference, mode):
    """Validate selection before importing a policy or creating any output."""
    if mode not in MODES:
        raise ValueError('Select an explicit operating mode')
    state = read(state_reference)
    package_reference = state['current_operating_request_package']
    package = read(package_reference)
    if (package['schema'] != 1 or package['kind'] != 'current_parameter_request_v1'
            or package['entry'] != reference(__file__)
            or package['controller'] != state['current_controller_candidate']
            or package['hardware_admission'] is not False
            or package['execution_entry_qualified'] is not False):
        raise ValueError('Current parameter entry, controller or scope differs')
    controller = package['controller']
    checked(controller)
    families = read(package['family_selection'])['families']
    selected = package['modes'][mode]
    family = families[selected['family']]
    if family['controller'] != controller:
        raise ValueError('Selected family uses another controller')
    build = read(family['selected_owner'])
    pins = {r['path']: r for r in build['files']}
    policy = selected['policy']
    if pins.get(policy['path']) != policy or Path(policy['path']).name != 'operating_admission.py':
        raise ValueError('Parameter policy is not pinned by the selected owner')
    checked(policy)
    evidence = read(package['current_acceptance'])
    if not evidence['audit_complete'] or evidence['controller'] != controller:
        raise ValueError('Controller evidence and parameter package differ')
    if reference(state_reference['path']) != state_reference:
        raise ValueError('Current status changed during request selection')
    return package_reference, policy, controller


def prepare(*, state_path, mode, output, task_id, stiffness, local_damping,
            coupling_damping):
    state_reference = reference(state_path)
    package, policy_reference, controller = selection(state_reference, mode)
    spec = importlib.util.spec_from_file_location(
        'selected_current_parameter_policy', policy_reference['path'])
    policy = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(policy)
    if (policy.CONTROLLER != controller or mode not in policy.PROFILES
            or reference(policy.__file__) != policy_reference):
        raise ValueError('Imported policy does not match the selected controller')
    if reference(state_path) != state_reference:
        raise ValueError('Current status changed before request preparation')
    # The original policy owns all coefficient mapping, numeric restrictions,
    # full parameter construction and exclusive output creation.
    result = policy.prepare(output=output, mode=mode, task_id=task_id,
                            stiffness=stiffness, local_damping=local_damping,
                            coupling_damping=coupling_damping)
    result.update(current_request_package=package, controller=controller,
                  prepared_from_state=state_reference,
                  physical_calls=0, parameters_applied=False,
                  execution_entry_qualified=False)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state', type=Path, default=STATUS)
    parser.add_argument('--mode', choices=MODES, required=True)
    parser.add_argument('--stiffness', type=float, required=True)
    parser.add_argument('--local-damping', type=float, required=True)
    parser.add_argument('--coupling-damping', type=float, required=True)
    parser.add_argument('--task', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = prepare(state_path=args.state, mode=args.mode, output=args.output,
                     task_id=args.task, stiffness=args.stiffness,
                     local_damping=args.local_damping,
                     coupling_damping=args.coupling_damping)
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
