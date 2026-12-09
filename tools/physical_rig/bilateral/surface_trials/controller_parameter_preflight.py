"""Compare a selected parameter artifact with every current consumer before spawn.

No ROS, imports of trial code, writes, or hardware I/O. Matching copies alone
are insufficient: the independent selected artifact is always the authority.
This checks configuration consistency, not physical suitability or admission.
"""
import ast
import hashlib
import json
import math
from pathlib import Path


def reference(path):
    path = Path(path).resolve()
    return {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'Duplicate parameter key: {key}')
        result[key] = value
    return result


def read_parameters(path):
    result = json.loads(Path(path).read_text(), object_pairs_hook=_unique_pairs)
    _validate(result)
    return result


def _validate(parameters):
    if not isinstance(parameters, dict) or not parameters:
        raise ValueError('Nonempty parameter dictionary required')
    for key, value in parameters.items():
        if not isinstance(key, str) or type(value) not in (str, bool, int, float):
            raise ValueError(f'Unsupported parameter: {key}')
        if type(value) in (int, float) and not math.isfinite(value):
            raise ValueError(f'Nonfinite parameter: {key}')


def require_equal(expected, actual, label):
    _validate(expected)
    _validate(actual)
    missing = sorted(expected.keys() - actual.keys())
    extra = sorted(actual.keys() - expected.keys())
    changed = sorted(key for key in expected.keys() & actual.keys()
                     if type(expected[key]) is not type(actual[key])
                     or expected[key] != actual[key])
    if missing or extra or changed:
        raise ValueError(f'{label}: missing={missing}, extra={extra}, changed={changed}')


def literal_fixed(path):
    """Read the generated literal without executing its imports or statements."""
    tree = ast.parse(Path(path).read_text())
    assignments = [node for node in tree.body if isinstance(node, ast.Assign)
                   and len(node.targets) == 1
                   and isinstance(node.targets[0], ast.Name)
                   and node.targets[0].id == 'FIXED']
    stores = [node for node in ast.walk(tree) if isinstance(node, ast.Name)
              and node.id == 'FIXED' and isinstance(node.ctx, ast.Store)]
    if len(assignments) != 1 or len(stores) != 1:
        raise ValueError('Exactly one literal FIXED assignment required')
    value = assignments[0].value
    if not isinstance(value, ast.Dict) or any(key is None for key in value.keys):
        raise ValueError('FIXED must be a literal dictionary without expansion')
    result = _unique_pairs([(ast.literal_eval(key), ast.literal_eval(item))
                            for key, item in zip(value.keys, value.values)])
    for node in ast.walk(tree):
        if isinstance(node, (ast.Attribute, ast.Subscript)) and isinstance(node.value, ast.Name) and node.value.id == 'FIXED':
            if isinstance(node, ast.Attribute) or isinstance(node.ctx, (ast.Store, ast.Del)):
                raise ValueError('FIXED mutation or method access is not allowed')
    _validate(result)
    return result


def check_bundle(selected, trial_parameters, supervisor, recorder, measurement,
                 timing_trace_file):
    canonical = read_parameters(selected)
    if 'timing_trace_file' in canonical:
        raise ValueError('Selected parameters must be independent of trial output')
    require_equal(canonical, read_parameters(trial_parameters), 'trial parameters')
    for role, path in [('supervisor', supervisor), ('recorder', recorder)]:
        require_equal(canonical, literal_fixed(path), role)
    plan = json.loads(Path(measurement).read_text(), object_pairs_hook=_unique_pairs)
    require_equal(canonical, plan['parameters'], 'measurement parameters')
    expected = dict(canonical, timing_trace_file=str(timing_trace_file))
    return {'passed': True, 'selected': reference(selected),
            'inputs': [reference(path) for path in
                       (trial_parameters, supervisor, recorder, measurement)],
            'expected_parameters': expected, 'parameter_count': len(expected),
            'hardware_admission': False}
