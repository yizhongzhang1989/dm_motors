"""One current trial description; historical references remain separate.

Pure configuration checks, with no ROS or motor I/O. Consumer bindings check
declared inputs, not arbitrary Python semantics. The existing actual parameter,
plan, process and restoration admission checks are still required.
"""
import ast
import json
from pathlib import Path

from controller_parameter_preflight import read_parameters, require_equal
from preparation_contract_gate import checked
from preparation_contract_gate_v2 import check_observation


ROLES = frozenset({'normal_raw', 'source_abort_raw', 'controller_replay',
                   'held', 'following_release', 'actual_motion', 'approach'})
FIELDS = frozenset({'schema', 'trial', 'positioning_trial', 'task_directory',
                    'hardware_directory', 'profile', 'parameters', 'measurement',
                    'evaluators', 'history'})


def unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'Duplicate key: {key}')
        result[key] = value
    return result


def read(path):
    return json.loads(Path(path).read_text(), object_pairs_hook=unique)


def literals(path, names):
    result = {}
    tree = ast.parse(Path(path).read_text(), filename=str(path))
    for node in tree.body:
        if not isinstance(node, ast.Assign):
            continue
        for target in node.targets:
            targets = list(target.elts) if isinstance(target, ast.Tuple) else [target]
            wanted = any(isinstance(t, ast.Name) and t.id in names for t in targets)
            if not wanted:
                continue
            value = ast.literal_eval(node.value)
            values = list(value) if isinstance(target, ast.Tuple) else [value]
            for name, item in zip(targets, values):
                if isinstance(name, ast.Name) and name.id in names:
                    if name.id in result:
                        raise ValueError(f'Repeated constant: {name.id}')
                    result[name.id] = item
    if result.keys() != names:
        raise ValueError(f'Missing profile constants: {names - result.keys()}')
    for name in names:
        stores = [node for node in ast.walk(tree) if isinstance(node, ast.Name)
                  and node.id == name and isinstance(node.ctx, ast.Store)]
        if len(stores) != 1:
            raise ValueError(f'Constant reassigned: {name}')
    for node in ast.walk(tree):
        if isinstance(node, (ast.Attribute, ast.Subscript)) and \
                isinstance(node.value, ast.Name) and node.value.id in names and \
                (isinstance(node, ast.Attribute) or isinstance(node.ctx, (ast.Store, ast.Del))):
            raise ValueError('Declared constant mutation or method access')
    return result


def context(manifest):
    if set(manifest) != FIELDS or type(manifest['schema']) is not int or manifest['schema'] != 1:
        raise ValueError('Exact current manifest schema required; do not merge legacy dictionaries')
    for key, prefix in [('trial', 'AB'), ('positioning_trial', 'B')]:
        value = manifest[key]
        if not isinstance(value, str) or not value.startswith(prefix) or not value[len(prefix):].isdigit():
            raise ValueError(f'Explicit current {key} required')
    for key in ['task_directory', 'hardware_directory']:
        if not isinstance(manifest[key], str) or not Path(manifest[key]).is_absolute():
            raise ValueError(f'Absolute {key} required')
    profile = literals(checked(manifest['profile']),
                       {'PROFILE_ID', 'PROTOCOL', 'ENTRY_MIN', 'ENTRY_MAX',
                        'FIRST_EXTRA', 'RETURN_END', 'P_CODE', 'D_CODE'})
    parameters = read_parameters(checked(manifest['parameters']))
    measurement = read(checked(manifest['measurement']))
    require_equal(parameters, measurement['parameters'], 'current measurement parameters')
    if measurement['source_profile'] != manifest['profile'] or \
            measurement['profile_id'] != profile['PROFILE_ID']:
        raise ValueError('Measurement belongs to another source profile')
    observation = check_observation(manifest['profile'], manifest['measurement'])
    if not isinstance(manifest['history'], list):
        raise ValueError('Historical references must be a separate list')
    for item in manifest['history']:
        checked(item)
    gains = [parameters[k] for k in ('coupling_damping', 'local_damping',
                                     'local_damping', 'stiffness', 'stiffness')]
    binding = {key: manifest[key] for key in ('trial', 'positioning_trial',
               'task_directory', 'hardware_directory', 'profile', 'parameters', 'measurement')}
    # The canonical manifest checks the complete measurement file hash above.
    # Do not duplicate that hash in evaluator source: the measurement's
    # provenance can itself reference the evaluator, creating a hash cycle.
    binding['measurement'] = {'path': manifest['measurement']['path']}
    binding.update(protocol=profile['PROTOCOL'], profile_id=profile['PROFILE_ID'],
                   replay_gains=gains)
    return dict(binding=binding, profile=profile, parameters=parameters,
                measurement=measurement, observation=observation)


def current_view(manifest):
    """Generate descriptive fields instead of copying a previous INITIAL.json."""
    c = context(manifest)
    p = c['profile']
    return dict(trial=manifest['trial'], positioning_trial=manifest['positioning_trial'],
                task_directory=manifest['task_directory'],
                hardware_directory=manifest['hardware_directory'],
                source_protocol=p['PROTOCOL'], profile_id=p['PROFILE_ID'],
                source_profile=manifest['profile'], selected_parameters=manifest['parameters'],
                measurement=manifest['measurement'],
                AB_entry_clearance=[p['ENTRY_MIN'], p['ENTRY_MAX']],
                additional_loading=p['FIRST_EXTRA'], return_end=p['RETURN_END'],
                source_codes={'P': p['P_CODE'], 'D': p['D_CODE']},
                replay_gains=c['binding']['replay_gains'], hardware_admission=False)


def check_view(manifest, supplied):
    expected = current_view(manifest)
    # JSON comparison preserves bool versus numeric differences, unlike ==.
    if json.dumps(supplied, sort_keys=True) != json.dumps(expected, sort_keys=True):
        raise ValueError('Current view conflicts with canonical manifest')
    return expected


def replay_arguments(manifest):
    return [str(value) for value in context(manifest)['binding']['replay_gains']]


def check_execution(manifest):
    """Require every actual evaluator, including failure paths, before startup.

    Each reviewed adapter must consume its CURRENT_BINDING for current paths
    and parameters. This declaration check supplements source review and v2
    admission; it does not certify that an arbitrary program uses its inputs.
    """
    expected = context(manifest)['binding']
    evaluators = manifest['evaluators']
    if not isinstance(evaluators, dict) or set(evaluators) != ROLES:
        raise ValueError('All seven actual evaluation entrypoints required')
    if len({item['path'] for item in evaluators.values()}) != len(ROLES):
        raise ValueError('Distinct evaluation entrypoints required')
    for role, item in evaluators.items():
        path = checked(item)
        declared = literals(path, {'CURRENT_BINDING', 'EVALUATION_ROLE'})
        actual = declared['CURRENT_BINDING']
        if declared['EVALUATION_ROLE'] != role:
            raise ValueError('Evaluation role differs from entrypoint')
        if json.dumps(actual, sort_keys=True) != json.dumps(expected, sort_keys=True):
            raise ValueError(f'{role}: stale current paths, protocol or replay parameters')
    return dict(passed=True, current=current_view(manifest), evaluators=evaluators,
                source_review_and_existing_v2_admission_still_required=True,
                hardware_admission=False)
