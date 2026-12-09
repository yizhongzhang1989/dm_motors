"""Immutable bindings for the retained B-only root and outer STOP program."""
import argparse
import hashlib
import importlib
import math
import os
from pathlib import Path
import sys
import time
from unloaded_runtime_context import read, checked, environment_reference
from b_positioning_profile import validate, validate_runtime, static_pose

_bound = None
_execution = None


def reference(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def configuration():
    global _bound
    ref = environment_reference('TASK_CONFIG')
    checked(ref)
    if _bound is not None:
        if _bound[0] != ref:
            raise ValueError('Positioning task changed within one process')
        if _bound[2] != dict(os.environ):
            raise ValueError('Positioning environment changed within one process')
        return _bound[1]
    c = read(ref)
    if c.get('schema') != 1 or c.get('role') != 'positioning' or type(c.get('hardware_admission')) is not bool:
        raise ValueError('Explicit B-only owner scope required')
    if c['runtime_profile'] != environment_reference('PROFILE'):
        raise ValueError('Positioning profile/environment mismatch')
    profile = validate(read(c['runtime_profile']), c['current_binding'])
    if profile['provenance']['execution_contract']!=c['execution_contract']:
        raise ValueError('Positioning static reference and task contract differ')
    for key in ('current_wrapper', 'current_binding', 'owner_bundle', 'runtime_build',
                'base_environment', 'execution_contract'):
        checked(c[key])
    for ref in read(c['owner_bundle'])['files']:
        checked(ref)
    for name, ref in c['supervisor_files'].items():
        if Path(ref['path']) != Path(c['supervisor']) / name:
            raise ValueError('Positioning supervisor outside selected runtime')
        checked(ref)
    if Path(c['supervisor']) != Path(c['runtime_build']['path']).parent / 'positioning/supervisor':
        raise ValueError('Positioning runtime/role mismatch')
    validate_runtime(profile,c['runtime_build'],c['supervisor_files'])
    expected = {k:v for k,v in read(c['base_environment']).items() if not k.startswith('DM_UNLOADED_')}
    for name, item in [('PROFILE', c['runtime_profile']), ('TASK_CONFIG', ref := environment_reference('TASK_CONFIG'))]:
        expected['DM_UNLOADED_' + name] = item['path']
        expected['DM_UNLOADED_' + name + '_SHA256'] = item['sha256']
    if dict(os.environ) != expected or expected.get('ROS_DOMAIN_ID') != '0' or expected.get('ROS_LOCALHOST_ONLY') != '0' or expected.get('LD_PRELOAD'):
        raise ValueError('Exact positioning owner environment required')
    c = dict(c, profile=profile, phase=read(c['execution_contract']))
    _bound = (environment_reference('TASK_CONFIG'), c, dict(os.environ))
    return c


def execution():
    global _execution
    if _execution is None:
        parser = argparse.ArgumentParser()
        parser.add_argument('--execution', required=True)
        parser.add_argument('--execution-sha256', required=True)
        args = parser.parse_args()
        ref = dict(path=args.execution, sha256=args.execution_sha256)
        c = configuration(); root = Path(c['task_directory'])
        if ref != reference(root/'EXECUTION.json'):
            raise ValueError('Exact selected positioning execution required')
        x = read(ref)
        if x['task_configuration'] != environment_reference('TASK_CONFIG') or x['parent_config'] != reference(root/'PARENT-CONFIG.json'):
            raise ValueError('Positioning execution belongs to another task')
        parent=read(x['parent_config']);profile=c['profile'];wire=read(reference(root/'CONFIG.json'))
        if (parent.get('runtime_profile')!=c['runtime_profile'] or parent.get('source_plan')!=profile['B_plan']
                or parent.get('source_binary')!=profile['B_source'] or parent.get('retained_C_plan')!=profile['retained_C_plan']
                or wire['plan']!=profile['B_plan']['path'] or wire['source_binary']!=profile['B_source']['path']
                or wire['source_sha256']!=profile['B_source']['sha256'] or wire['hardware_admission'] is not c['hardware_admission']):
            raise ValueError('Positioning source, descriptor or retained C plan differs')
        admission = read(x['admission'])
        if admission.get('passed') is not True or admission['hardware_admission'] is not c['hardware_admission']:
            raise ValueError('Positioning admission scope differs')
        for item in admission['ingress_files']:
            checked(item)
        recovery = read(x['recovery_preparation']); rc = read(recovery['configuration'])
        checks = read(x['recovery_checks'])
        if (rc['purpose'] != 'restoration' or rc['runtime_profile'] != c['runtime_profile']
                or rc['current_binding'] != c['current_binding'] or checks['plan'] != recovery['plan']
                or checks['bindings'] != recovery['bindings']):
            raise ValueError('Positioning normal recovery differs from selected task/core')
        if c['hardware_admission'] and (not checks.get('passed') or not rc['hardware_admission']):
            raise ValueError('Actual positioning recovery is not prepared')
        _execution = x
    return _execution


def prepare_imports():
    c = configuration(); w = Path(c['workspace'])
    sys.path[:0] = [str(Path(__file__).parent), c['supervisor'], str(w.parent), str(w), c['tools']]


def current_wrapper():
    c = configuration(); p = Path(c['current_wrapper']['path'])
    module = importlib.import_module(p.stem)
    if Path(module.__file__).resolve() != p.resolve() or module.D != read(c['current_binding']):
        raise ValueError('Positioning current core wrapper differs')
    return module


def admit():
    c = configuration(); x=execution(); phase = c['phase']
    if not c['hardware_admission'] or phase.get('hardware_admission') is not True or c['profile']['provenance'].get('software_fixture'):
        raise ValueError('Software positioning task cannot execute')
    if (not all(type(phase.get(k))in (float,int) and math.isfinite(phase[k]) for k in ('phase_deadline','preparation_deadline'))
            or time.monotonic() + 150 >= phase['phase_deadline']
            or time.monotonic() >= phase['preparation_deadline'] or Path(phase['closed_marker']).exists()):
        raise ValueError('Closed or expired positioning task')
    if phase.get('maximum_B_calls') != 1 or phase.get('maximum_AC_calls') != 0:
        raise ValueError('Exactly one B positioning call and no AC motion required')
    if phase.get('B_trial')!=c['trial_id'] or phase.get('B_physical_invocation')!=x['physical_invocation']:
        raise ValueError('Positioning trial/ordinal differs from prospective contract')
    if (Path(c['task_directory'])/'PHYSICAL-INTENT.json').exists():
        raise ValueError('Positioning intent is single use')


def verify_entry(initial):
    return static_pose(initial, configuration()['profile'])


def intent(command, initial):
    c = configuration(); x = execution()
    return dict(at=time.monotonic(), trial=c['trial_id'], prior_motion_invocations=x['physical_invocation']-1,
        this_invocation=x['physical_invocation'], maximum_invocations=1, command=command,
        configuration=reference(Path(c['task_directory'])/'CONFIG.json'), current_binding=c['current_binding'],
        conditional_recovery=x['recovery_checks'], runtime_profile=c['runtime_profile'], initial=initial,
        automatic_retry=False)


def terminal_metadata(result):
    c = configuration(); root = Path(c['task_directory']); owned = []
    spawn = root/'PARENT-SPAWN.json'
    if spawn.exists():
        owned.append(read(reference(spawn)))
    child_dir = Path(c['output_directory'])/'owner'
    for name in ('source.PID.json', 'monitor.PID.json'):
        p = child_dir/name
        if p.exists():
            owned.append(read(reference(p)))
    if {r['pid'] for r in result['owned_children']} != {r['pid'] for r in owned[1:]}:
        # A failed owner may leave no RESULT; still preserve every witnessed
        # child. The common restoration checker rejects any live process.
        if result['owned_children']:
            raise ValueError('Positioning child retirement records differ')
    return dict(result, parent_started=spawn.exists(), parent_spawn=reference(spawn) if spawn.exists() else None,
        owned=owned, task_configuration=environment_reference('TASK_CONFIG'),
        current_binding=c['current_binding'], runtime_profile=c['runtime_profile'])
