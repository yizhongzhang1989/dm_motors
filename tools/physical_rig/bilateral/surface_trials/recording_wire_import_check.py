"""Check the recorder's actual import precedence without starting acquisition.

Run in a fresh Python process using the recording environment. Loading the
actual recorder with a non-main name executes its import/path setup, but never
calls main(), starts readers, or creates a motor publisher.
"""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import runpy
import sys


def reference(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def check(recorder, recorder_sha, expected_wire, wire_sha):
    recorder, expected_wire = Path(recorder).resolve(), Path(expected_wire).resolve()
    if reference(recorder)['sha256'] != recorder_sha:
        raise ValueError('Recorder differs from the bound source')
    if reference(expected_wire)['sha256'] != wire_sha:
        raise ValueError('Expected wire implementation differs from the bound source')
    if 'ab_recording_wire' in sys.modules:
        raise ValueError('Use a fresh interpreter to check import precedence')
    tree = ast.parse(recorder.read_text())
    imports = [n for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)
               and n.module == 'ab_recording_wire']
    if len(imports) != 1 or [(a.name, a.asname) for a in imports[0].names] != [('RecordingWire', None)]:
        raise ValueError('Review the changed recorder import contract')
    # The physical entry prepends its own directory before run_path; recorder
    # setup may prepend supervisor again. Preserve that real precedence.
    sys.path.insert(0, str(recorder.parent))
    runpy.run_path(str(recorder), run_name='recording_import_audit')
    scope = {}
    exec(compile(ast.Module(body=imports, type_ignores=[]), str(recorder), 'exec'), scope)
    module = sys.modules[scope['RecordingWire'].__module__]
    selected = reference(module.__file__)
    expected = dict(path=str(expected_wire), sha256=wire_sha)
    return dict(passed=selected == expected, recorder=reference(recorder),
                expected=expected, imported=selected,
                imported_class=scope['RecordingWire'].__qualname__,
                recorder_main_called=False, hardware_io=False,
                scope='Actual recorder module setup and exact RecordingWire import; full recorder lifecycle is a separate requirement.')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--recorder', required=True)
    p.add_argument('--recorder-sha256', required=True)
    p.add_argument('--wire', required=True)
    p.add_argument('--wire-sha256', required=True)
    p.add_argument('--output', required=True)
    a = p.parse_args()
    result = check(a.recorder, a.recorder_sha256, a.wire, a.wire_sha256)
    with Path(a.output).open('x') as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result))
    raise SystemExit(0 if result['passed'] else 1)
