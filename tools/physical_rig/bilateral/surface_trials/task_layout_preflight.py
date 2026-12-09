"""Read-only filesystem checks for the finite B task launcher; no ROS or motor I/O.

This verifies the deliberately small launcher grammar (D/execute_once.py and
Q/run_recovery*.py). It does not replace runtime STOP, identity or motion checks.
"""
import ast
import os
from pathlib import Path


def check(config, task_directory, runner, recovery):
    task_directory, runner, recovery = map(Path, (task_directory, runner, recovery))
    output = Path(config['output'])
    if output != task_directory / 'workflow' or not output.is_dir():
        raise ValueError('Prepared workflow directory is required')
    if any((output / role).exists() for role in ('owner', 'monitor')):
        raise ValueError('Task output already consumed; no implicit retry')
    if not os.access(output, os.W_OK | os.X_OK):
        raise ValueError('Workflow directory is not writable/searchable')
    for key in ('source_binary', 'plan'):
        path = Path(config[key])
        if not path.is_file() or path.stat().st_size == 0:
            raise ValueError(f'Missing nonempty {key}')
    if not os.access(config['source_binary'], os.X_OK):
        raise ValueError('Source binary is not executable')
    expected = {'D': task_directory / 'execute_once.py', 'Q': recovery}
    seen = []
    for node in ast.walk(ast.parse(runner.read_text())):
        if (isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div)
                and isinstance(node.left, ast.Name)
                and isinstance(node.right, ast.Constant)
                and isinstance(node.right.value, str)
                and node.right.value.endswith('.py')):
            variable, filename = node.left.id, node.right.value
            if variable not in expected or filename != expected[variable].name:
                raise ValueError(f'Unexpected launcher script: {variable}/{filename}')
            path = expected[variable]
            if not path.is_file():
                raise ValueError(f'Missing launcher script: {path}')
            ast.parse(path.read_text())
            seen.append(variable)
    if sorted(seen) != ['D', 'Q'] or recovery.parent != runner.parent:
        raise ValueError('Exactly one task and one colocated recovery entry required')
    return {'passed': True, 'workflow': str(output),
            'task_entry': str(expected['D']), 'recovery_entry': str(recovery),
            'scope': 'Filesystem and finite launcher layout only; no hardware admission'}
