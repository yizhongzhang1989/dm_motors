"""Apply an explicitly measured rig condition without changing the shared baseline."""
import copy
import hashlib
import math
from pathlib import Path

import yaml


def apply_friction_condition(models, path):
    path = Path(path).expanduser().resolve()
    condition = yaml.safe_load(path.read_text())
    if not isinstance(condition, dict) or condition.get('schema_version') != 1 or \
            condition.get('status') != 'measured_rig_friction_condition':
        raise ValueError('Expected a versioned measured rig friction condition')
    if not isinstance(models, dict) or models.get('schema_version') != 1:
        raise ValueError('Friction conditions require a versioned measured motor model')
    overrides = condition.get('simulation_overrides')
    if not isinstance(overrides, dict) or set(overrides) != {'motor_1', 'motor_2', 'motor_3'}:
        raise ValueError('Friction condition must explicitly cover all three rig axes')
    fields = {'coulomb_friction', 'viscous_friction', 'viscous_saturation_velocity'}
    result = copy.deepcopy(models)
    for axis, parameters in overrides.items():
        if not isinstance(parameters, dict) or set(parameters) != fields or any(
                type(value) not in (int, float) or not math.isfinite(value) or value < 0
                for value in parameters.values()):
            raise ValueError('Friction condition requires finite nonnegative sliding-friction fields')
        evidence = condition.get('motor_evidence', {}).get(axis, {})
        if evidence.get('status') not in ('measured', 'assumed') or set(evidence.get('parameters', [])) != fields:
            raise ValueError('Each friction override must declare its measured or assumed provenance')
        if axis not in result['motors']:
            raise ValueError('Missing rig motor model: ' + axis)
        motor = result['motors'][axis]
        motor['parameters'].update(parameters)
        # A previous fit must not be presented as evidence for replaced values.
        for name, previous in list(motor['evidence'].items()):
            if fields.intersection(previous.get('parameters', [])):
                motor.setdefault('prior_friction_evidence', {})[name] = copy.deepcopy(previous)
                remaining = [field for field in previous['parameters'] if field not in fields]
                if remaining:
                    previous['parameters'] = remaining
                else:
                    del motor['evidence'][name]
        motor['evidence']['operating_condition_friction'] = {
            **evidence, 'source': str(path), 'source_sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
    return result
