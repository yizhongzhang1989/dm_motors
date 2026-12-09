"""Check the two preceding-wrapper references before restoration admission.

This is a read-only path check, complementary to restoration_binding_check.
It does not import the wrapper or start a restoration process.
"""
import ast
from pathlib import Path


def check(transition_source, finalizer_source, current_wrapper):
    transition = Path(transition_source).resolve()
    finalizer = Path(finalizer_source).resolve()
    current = Path(current_wrapper).resolve(strict=True)
    if transition.parent != finalizer.parent:
        raise ValueError('Transition and finalizer must share the stage directory')
    tree = ast.parse(transition.read_text(), filename=str(transition))
    imported = [alias.name for node in ast.walk(tree) if isinstance(node, ast.Import)
                for alias in node.names if alias.asname == 'z']
    if imported != [current.stem]:
        raise ValueError(f'Transition current wrapper: expected {current.stem}, found {imported}')
    if (transition.parent.parent / (imported[0] + '.py')).resolve() != current:
        raise ValueError('Current wrapper is outside the bound parent directory')

    tree = ast.parse(finalizer.read_text(), filename=str(finalizer))
    templates = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign):
            continue
        if not any(isinstance(t, ast.Name) and t.id == 'source' for t in node.targets):
            continue
        value = node.value
        if not (isinstance(value, ast.Call) and not value.args and not value.keywords
                and isinstance(value.func, ast.Attribute) and value.func.attr == 'read_text'):
            continue  # The later string splice also assigns to source.
        path = value.func.value
        if not (isinstance(path, ast.BinOp) and isinstance(path.op, ast.Div)
                and isinstance(path.left, ast.Name) and path.left.id == 'N'
                and isinstance(path.right, ast.Constant) and isinstance(path.right.value, str)):
            raise ValueError('Unsupported finalizer wrapper template expression')
        templates.append((finalizer.parent.parent / path.right.value).resolve())
    if templates != [current]:
        raise ValueError(f'Finalizer current template: expected {current}, found {templates}')
    return dict(passed=True, current_wrapper=str(current),
                transition=str(transition), finalizer=str(finalizer),
                hardware_admission=False)
