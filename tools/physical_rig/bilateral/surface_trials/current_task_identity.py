"""Bind only current task identity; never transform historical provenance.

This is a metadata consistency check, not hardware admission. Call after source
assembly and before freezing any startup or execution pins.
"""
from pathlib import Path
import re


def _identity(manifest):
    trial = manifest.get('trial')
    if not isinstance(trial, str) or not re.fullmatch(r'AB[1-9][0-9]*', trial):
        raise ValueError('Explicit bilateral trial identity required')
    fields = ('phase_directory', 'task_directory', 'hardware_directory')
    paths = {}
    for key in fields:
        value = manifest.get(key)
        if not isinstance(value, str) or not Path(value).is_absolute():
            raise ValueError('Explicit absolute current path required: ' + key)
        paths[key] = str(Path(value).resolve())
    if len(set(paths.values())) != len(paths):
        raise ValueError('Phase, task and hardware directories must be distinct')
    return dict(paths, expected_trial=trial)


def bind(initial, manifest):
    """Return a shallow copy with four explicit current fields assigned once.

    No substring replacements or recursive edits are performed. Existing
    historical path/hash objects retain both their values and their identity.
    Reapplying this function with the same manifest has no additional effect.
    """
    return dict(initial, **_identity(manifest))


def check(initial, manifest, *, timing_trace_file=None):
    wanted = _identity(manifest)
    if any(initial.get(key) != value for key, value in wanted.items()):
        raise ValueError('Current task identity differs from explicit manifest')
    if timing_trace_file is not None:
        expected = str(Path(wanted['hardware_directory']) / 'controller-timing.csv')
        if timing_trace_file != expected:
            raise ValueError('Actual timing trace belongs to another task')
    return dict(passed=True, current_identity=wanted, hardware_admission=False)
