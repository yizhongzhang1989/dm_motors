"""Reject module import aliases overwritten in a trial runner's outer scope.

Reads syntax only: it must never import a runner or contact hardware. This
targeted check does not establish general runtime correctness.
"""
import ast
from pathlib import Path


class _Bindings(ast.NodeVisitor):
    def __init__(self):
        self.imports = {}
        self.other = {}

    def record(self, name, node):
        self.other.setdefault(name, []).append(node.lineno)

    def visit_Import(self, node):
        for item in node.names:
            self.imports.setdefault(item.asname or item.name.split('.')[0], []).append(node.lineno)

    def visit_ImportFrom(self, node):
        for item in node.names:
            if item.name == '*':
                raise ValueError('Wildcard import cannot establish outer binding identity')
            self.imports.setdefault(item.asname or item.name, []).append(node.lineno)

    def visit_Name(self, node):
        if isinstance(node.ctx, (ast.Store, ast.Del)):
            self.record(node.id, node)

    def visit_FunctionDef(self, node):
        self.record(node.name, node)
        for value in node.decorator_list + node.args.defaults + [v for v in node.args.kw_defaults if v]:
            self.visit(value)

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_ClassDef(self, node):
        self.record(node.name, node)
        for value in node.decorator_list + node.bases + [v.value for v in node.keywords]:
            self.visit(value)

    def visit_Lambda(self, node):
        for value in node.args.defaults + [v for v in node.args.kw_defaults if v]:
            self.visit(value)

    def visit_ExceptHandler(self, node):
        if node.name:
            self.record(node.name, node)
        self.generic_visit(node)

    def visit_ListComp(self, node):
        # Comprehension iteration variables have their own Python 3 scope.
        # Assignment expressions bind in the containing scope.
        for value in ast.walk(node):
            if isinstance(value, ast.NamedExpr):
                self.visit(value.target)

    visit_SetComp = visit_ListComp
    visit_DictComp = visit_ListComp
    visit_GeneratorExp = visit_ListComp


def check(path):
    path = Path(path)
    visitor = _Bindings()
    visitor.visit(ast.parse(path.read_text(), filename=str(path)))
    conflicts = {name: dict(import_lines=lines, other_binding_lines=visitor.other.get(name, []))
                 for name, lines in visitor.imports.items()
                 if name in visitor.other or len(lines) != 1}
    if conflicts:
        raise ValueError('Outer import alias rebound: ' + repr(conflicts))
    return dict(passed=True, imported_bindings=visitor.imports,
                runner_imported=False, hardware_admission=False,
                scope='Outer import identity only; runtime configuration and full startup checks remain required')
