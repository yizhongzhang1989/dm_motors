"""Read-only preflight of generated restoration finalizer output bindings.

This checks path identity and output availability, not physical restoration safety.
Run before admitting a trial; --allow-existing is only for historical replay.
"""
import argparse
import ast
from pathlib import Path


def check(source, transition, output, wrapper, *, allow_existing=False):
    source = Path(source).resolve()
    expected = dict(T=Path(transition).resolve(), O=Path(output).resolve(),
                    wrapper=Path(wrapper).resolve())
    values = dict(W=source.parent, N=source.parent.parent)
    bindings = {key: [] for key in expected}

    def path_value(node):
        if isinstance(node, ast.Name) and node.id in values:
            return values[node.id]
        if (isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div)
                and isinstance(node.right, ast.Constant)
                and isinstance(node.right.value, str)):
            return path_value(node.left) / node.right.value
        raise ValueError('Unsupported binding expression: ' + ast.unparse(node))

    tree = ast.parse(source.read_text(), filename=str(source))
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign):
            continue
        for target in node.targets:
            if isinstance(target, ast.Name) and target.id in expected:
                bindings[target.id].append(path_value(node.value).resolve())
    for name, want in expected.items():
        if bindings[name] != [want]:
            raise ValueError(f'{name}: expected one binding to {want}; found {bindings[name]}')
    if not allow_existing:
        for name in ('O', 'wrapper'):
            if expected[name].exists():
                raise ValueError(f'{name}: output already exists: {expected[name]}')
    return {name: str(value) for name, value in expected.items()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True)
    parser.add_argument('--transition', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--wrapper', required=True)
    parser.add_argument('--allow-existing', action='store_true')
    args = vars(parser.parse_args())
    print(check(**args))
