"""Check the outer runner's source_refs without importing or running the runner.

This supplements full parent/monitor configuration checks. It checks the initial
source_refs list and every cfg['source_refs'].extend call, including shared
historical inputs. Runtime outputs need individual, explicit declarations; their
eventual hashes still have to pass the ordinary complete configuration loader.
"""
import ast
import hashlib
from pathlib import Path
from types import SimpleNamespace


def check(source, bindings, *, generated_paths=()):
    source = Path(source)
    tree = ast.parse(source.read_text(), filename=str(source))
    generated = {str(Path(p).resolve()) for p in generated_paths}
    expressions = []
    for node in ast.walk(tree):
        if isinstance(node, ast.keyword) and node.arg == 'source_refs':
            expressions.append(node.value)
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'extend'
                and ast.unparse(node.func.value) == "cfg['source_refs']"):
            if len(node.args) != 1 or node.keywords:
                raise ValueError('Unsupported source_refs extension')
            expressions.append(node.args[0])
    if not expressions:
        raise ValueError('No outer source_refs found')

    def ref(path):
        path = Path(path).resolve()
        if str(path) in generated:
            return dict(path=str(path), generated_at_runtime=True)
        return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())

    # Evaluate only path/list construction and the read-only ref function. In
    # particular, never import this runner: importing it can start hardware.
    permitted = (ast.List, ast.Tuple, ast.ListComp, ast.comprehension, ast.Name,
                 ast.Load, ast.Store, ast.Constant, ast.BinOp, ast.Div,
                 ast.Subscript, ast.Call, ast.Attribute)
    scope = dict(bindings)
    scope.update(__builtins__={}, m=SimpleNamespace(ref=ref))
    rows = []
    for expression in sorted(expressions, key=lambda n: n.lineno):
        for node in ast.walk(expression):
            if not isinstance(node, permitted):
                raise ValueError('Unsupported source_refs syntax: ' + ast.unparse(node))
            if isinstance(node, ast.Call) and (
                    ast.unparse(node.func) != 'm.ref' or len(node.args) != 1
                    or node.keywords):
                raise ValueError('Only m.ref(path) calls are allowed')
            if isinstance(node, ast.Attribute) and ast.unparse(node) != 'm.ref':
                raise ValueError('Attribute access is not allowed')
            if isinstance(node, ast.comprehension) and (
                    node.is_async or node.ifs or not isinstance(node.target, ast.Name)):
                raise ValueError('Unsupported source_refs comprehension')
        values = eval(compile(ast.Expression(expression), str(source), 'eval'), scope)
        if not isinstance(values, (list, tuple)):
            raise ValueError('source_refs must be a list or tuple')
        for value in values:
            if not isinstance(value, dict) or 'path' not in value:
                raise ValueError('Invalid source reference')
            path = str(Path(value['path']).resolve())
            if value.get('generated_at_runtime'):
                if path not in generated:
                    raise ValueError('Undeclared runtime output: ' + path)
            elif value != ref(path):
                raise ValueError('Source reference changed: ' + path)
            rows.append(value)
    return dict(passed=True, scope='outer source_refs only',
                source=ref(source), expressions=len(expressions), references=rows,
                runtime_outputs_require_complete_config_check=True,
                hardware_admission=False)
