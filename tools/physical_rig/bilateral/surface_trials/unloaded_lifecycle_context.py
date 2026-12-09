"""Immutable inputs for the existing disabled core transition and audit.

Loading and inspecting this context never initializes ROS or changes a process.
Only admit_transition creates a one-attempt intent, after explicit admission.
"""
import importlib
import json
import math
import os
from pathlib import Path
import sys
import time

from unloaded_runtime_context import checked, read, environment_reference

_bound = None


def reference():
    return environment_reference('LIFECYCLE_CONFIG')


def configuration():
    global _bound
    ref=reference();checked(ref)
    if _bound is not None:
        if _bound[0]!=ref:raise ValueError('Lifecycle context changed within one process')
        return _bound[1]
    c=read(ref)
    if c.get('schema')!=1 or c.get('purpose') not in ('startup','restoration'):
        raise ValueError('Explicit unloaded lifecycle purpose required')
    if c['runtime_profile']!=environment_reference('PROFILE'):
        raise ValueError('Lifecycle belongs to another runtime profile')
    profile=read(c['runtime_profile']);task=read(c['task_plan'])
    if task.get('runtime_profile')!=c['runtime_profile']:
        raise ValueError('Restoration task belongs to another runtime profile')
    if profile['role'] not in ('active','passive','positioning'):
        raise ValueError('Unknown unloaded role')
    if profile['role']=='positioning':
        from b_positioning_profile import validate
        validate(profile,c['current_binding'])
        if c['purpose']!='restoration':
            raise ValueError('B positioning only selects ordinary disabled restoration')
    phase=read(c['execution_contract'])
    if (type(phase['phase_deadline'])not in(int,float) or not math.isfinite(phase['phase_deadline'])
            or phase['phase_deadline']<=0 or type(c['hardware_admission'])is not bool):
        raise ValueError('Immutable finite execution contract required')
    workspace=Path(c['workspace']);supervisor=Path(c['supervisor'])
    if not workspace.is_absolute() or not supervisor.is_absolute() or not supervisor.is_dir():
        raise ValueError('Absolute workspace and selected supervisor required')
    for key in ('transition','binding','wrapper','receipt','pending_manifest'):
        path=Path(c['paths'][key])
        if not path.is_absolute():raise ValueError('Absolute lifecycle output path required')
    if len(set(c['paths'].values()))!=len(c['paths']):
        raise ValueError('Distinct lifecycle output paths required')
    for key in ('current_wrapper','current_binding','runtime_build','lifecycle_bundle'):
        checked(c[key])
    bundle=read(c['lifecycle_bundle'])
    for item in bundle['files']:checked(item)
    for item in c['modules'].values():checked(item)
    if set(c['modules'])!={'rate','candidate_scheduling','normal_scheduling'}:
        raise ValueError('Exact lifecycle module selection required')
    for name,item in c['supervisor_files'].items():
        if Path(item['path'])!=supervisor/name:raise ValueError('Supervisor source outside selected runtime')
        checked(item)
    if profile['role']=='positioning':
        from b_positioning_profile import validate_runtime
        validate_runtime(profile,c['runtime_build'],c['supervisor_files'])
    for name in ('free_lower_disabled_recovery.py','free_lower_startup_geometry.py',
                 'disabled_geometry_binding.py','inclusive_float_interval.py','frozen_native_geometry.py'):
        if name not in c['supervisor_files']:raise ValueError('Missing lifecycle geometry closure')
    c=dict(c,profile=profile,phase=phase)
    _bound=(ref,c)
    return c


def prepare_imports():
    c=configuration();workspace=Path(c['workspace'])
    sys.path[:0]=[c['supervisor'],str(workspace),str(workspace.parent),str(Path(__file__).parent)]


def path(name):
    return Path(configuration()['paths'][name])


def workspace():
    return Path(configuration()['workspace'])


def module(name):
    c=configuration();ref=c['current_wrapper'] if name=='current_wrapper' else c['modules'][name]
    checked(ref);p=Path(ref['path']);sys.path.insert(0,str(p.parent))
    value=importlib.import_module(p.stem)
    if Path(value.__file__).resolve()!=p.resolve():raise ValueError('Lifecycle module import collision')
    return value


def geometry(kind):
    role=configuration()['profile']['role']
    name=('b_disabled_lifecycle_geometry' if role=='positioning' else
          ('loaded_witnessed_cycle'if kind=='selected'else'positive_full_cycle_geometry')if role=='active'else'passive_current_input_p82_cycle26')
    ref=configuration()['supervisor_files'][name+'.py'];checked(ref)
    value=importlib.import_module(name)
    if Path(value.__file__).resolve()!=Path(ref['path']).resolve():raise ValueError('Lifecycle geometry import collision')
    return value


def deadline(now):
    if not math.isfinite(now) or now<=0:raise ValueError('Finite monotonic transition start required')
    c=configuration()
    # A phase timeout prevents another experiment, but must not prevent the
    # already-needed disabled cleanup. Both operations retain their 180s cap.
    return now+180. if c['purpose']=='restoration' else min(now+180.,c['phase']['phase_deadline'])


def admit_transition():
    c=configuration();now=time.monotonic()
    if c['hardware_admission']is not True or c['phase'].get('hardware_admission')is not True:
        raise ValueError('Prepared software context has no hardware admission')
    if c['purpose']=='startup':
        if now>=c['phase']['phase_deadline'] or Path(c['phase']['closed_marker']).exists():
            raise ValueError('Closed or expired phase cannot start a core transition')
    intent=dict(at=now,pid=os.getpid(),configuration=reference(),purpose=c['purpose'],
                no_enable=True,maximum_calls=1,automatic_retry=False)
    with (path('transition')/'LIFECYCLE-INTENT.json').open('x')as stream:
        json.dump(intent,stream,indent=2);stream.write('\n')


def check_binding(bind,plan):
    c=configuration()
    from b_positioning_profile import broker_C_plan
    if (bind.get('lifecycle_config')!=reference() or plan['task_plan']!=c['task_plan']
            or plan['current_binding']!=c['current_binding'] or plan['C_plan']!=broker_C_plan(c['profile'])):
        raise ValueError('Current lifecycle, normal recovery and source task differ')
    if bind['current_wrapper']!=c['current_wrapper']:
        raise ValueError('Current lifecycle wrapper differs')
    checked(bind['current_wrapper']);checked(plan['current_binding']);checked(plan['task_plan'])
    if module('current_wrapper').D!=read(c['current_binding']):
        raise ValueError('Selected wrapper and current core record differ')
    if path('pending_manifest').parent!=Path(bind['current_manifest']['path']).parent:
        raise ValueError('Deployment manifest replacement must stay on its original filesystem')
    if any(Path(item['path']).name=='INITIAL.json'for item in bind['source_pins']):
        raise ValueError('Mutable phase bookkeeping cannot be a runtime/restoration dependency')
