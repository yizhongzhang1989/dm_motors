"""Pure preparation checks for the three observed AB753 packaging failures.

Run after assembling a task and before its core transition/controller startup.
This verifies file/parameter/parser provenance, not hardware suitability.
"""
import ast
import importlib.util
import json
from pathlib import Path

from controller_parameter_preflight import check_bundle, read_parameters, reference, require_equal


def checked(item):
    if not isinstance(item, dict) or set(item) != {'path', 'sha256'}:
        raise ValueError('Exact file reference required')
    if reference(item['path']) != item:
        raise ValueError(f'File changed: {item["path"]}')
    return Path(item['path'])


def check_entrypoints(paths):
    if not paths or len(set(map(str, paths))) != len(paths):
        raise ValueError('Nonempty unique execution entrypoints required')
    for path in paths:
        ast.parse(Path(path).read_text(), filename=str(path))
    return [reference(path) for path in paths]


def check_baseline(previous_review, previous_parameters, selected, declared_delta):
    review = json.loads(checked(previous_review).read_text())
    if review.get('protocol_passed') is not True:
        raise ValueError('Previous actual physical parameter readback required')
    readback_ref = review['parameters']
    readback = read_parameters(checked(readback_ref))
    if 'timing_trace_file' not in readback:
        raise ValueError('Previous runtime readback must include its trace path')
    del readback['timing_trace_file']
    previous = read_parameters(checked(previous_parameters))
    require_equal(readback, previous, 'historical baseline versus actual readback')
    current = read_parameters(checked(selected))
    if previous.keys() != current.keys():
        raise ValueError('Parameter schema changed')
    delta = {key: [previous[key], current[key]] for key in previous
             if previous[key] != current[key] or type(previous[key]) is not type(current[key])}
    if delta != declared_delta:
        raise ValueError(f'Undeclared parameter delta: {delta}')
    return {'previous_readback': readback_ref, 'actual_delta': delta}


def check_parser(module_ref, result_ref, assembler_ref):
    path = checked(module_ref)
    checked(assembler_ref)
    result = json.loads(checked(result_ref).read_text())
    spec = importlib.util.spec_from_file_location('current_retained_parser_admission', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if module.EXPECTED_CHECKER != assembler_ref or result['checker'] != assembler_ref:
        raise ValueError('Current assembler/parser admission provenance differs')
    module.check({'plan': result['plan'], 'source_binary': result['source_binary']}, result_ref)
    return {'parser': result['retained_parser'], 'assembler': assembler_ref}


def check(manifest):
    entrypoints = check_entrypoints(manifest['entrypoints'])
    bundle = check_bundle(**manifest['parameter_bundle'])
    if bundle['selected'] != manifest['baseline']['selected']:
        raise ValueError('Baseline and execution bundle select different parameters')
    baseline = check_baseline(**manifest['baseline'])
    parser = check_parser(**manifest['parser'])
    return {'passed': True, 'entrypoints': entrypoints, 'parameters': bundle,
            'baseline': baseline, 'parser': parser, 'hardware_IO': False,
            'hardware_admission': False}
