"""Run the retained paired32 reader against one exact disabled core/profile.

It uses the original ROS read-only request whitelist and raw80/81 joins.
This program has no controller launch, enable, target or register-write API.
"""
import importlib
import json
import math
import os
from pathlib import Path
import sys
import time

from unloaded_runtime_context import read,checked,environment_reference
from unloaded_task_context import file_reference

MAXIMUM_OWNER_SECONDS = 40.


def entry_configuration():
    c=read(environment_reference('ENTRY_CONFIG'))
    if c['runtime_profile']!=environment_reference('PROFILE'):
        raise ValueError('Entry reader/profile environment differs')
    for key in ('runtime_profile','current_wrapper','current_binding','execution_contract','owner_bundle','validator','base_environment'):
        checked(c[key])
    for ref in read(c['owner_bundle'])['files']:checked(ref)
    checked(c['runtime_build'])
    for ref in c['supervisor_files']:checked(ref)
    profile=read(c['runtime_profile'])
    from static_entry_profile import PROFILE_ID as STATIC_PROFILE_ID, validate as validate_static
    if profile.get('profile_id') == STATIC_PROFILE_ID:
        if profile['provenance']['execution_contract'] != c['execution_contract']:
            raise ValueError('Static reader contract differs from its original specification')
        validate_static(profile, read(c['execution_contract']))
    if Path(c['supervisor'])!=Path(c['runtime_build']['path']).parent/profile['role']/'supervisor':
        raise ValueError('Entry supervisor differs from selected runtime')
    expected={k:v for k,v in read(c['base_environment']).items()if not k.startswith('DM_UNLOADED_')}
    for kind,ref in [('PROFILE',c['runtime_profile']),('ENTRY_CONFIG',environment_reference('ENTRY_CONFIG'))]:
        expected['DM_UNLOADED_'+kind]=ref['path'];expected['DM_UNLOADED_'+kind+'_SHA256']=ref['sha256']
    if dict(os.environ)!=expected:raise ValueError('Actual entry environment differs')
    if expected.get('ROS_DOMAIN_ID')!='0'or expected.get('ROS_LOCALHOST_ONLY')!='0'or expected.get('LD_PRELOAD'):
        raise ValueError('Read-only physical entry requires domain0/local0 without preload')
    if type(c['hardware_admission'])is not bool:raise ValueError('Explicit entry hardware scope required')
    return c


def entry_geometry():
    c=entry_configuration()
    from static_entry_profile import PROFILE_ID as STATIC_PROFILE_ID
    if read(c['runtime_profile']).get('profile_id') == STATIC_PROFILE_ID:
        path=Path(__file__).parent/'static_disabled_geometry.py'
        if file_reference(path) not in read(c['owner_bundle'])['files']:
            raise ValueError('Static read geometry is outside pinned owner bundle')
        value=importlib.import_module('static_disabled_geometry')
        if Path(value.__file__).resolve()!=path.resolve():
            raise ValueError('Static read geometry import collision')
        return value
    name='free_lower_startup_geometry'
    p=Path(c['supervisor'])/(name+'.py')
    if file_reference(p)not in c['supervisor_files']:raise ValueError('Entry geometry is outside pinned supervisor')
    value=importlib.import_module(name)
    if Path(value.__file__).resolve()!=p.resolve():raise ValueError('Entry geometry import collision')
    return value


def run():
    c=entry_configuration();phase=read(c['execution_contract']);profile=read(c['runtime_profile'])
    if c['hardware_admission']is not True or phase.get('hardware_admission')is not True:
        raise ValueError('Software entry cannot read the physical rig')
    if profile.get('provenance',{}).get('software_fixture'):
        raise ValueError('Software geometry cannot select physical entry')
    if not math.isfinite(phase['phase_deadline'])or time.monotonic()+MAXIMUM_OWNER_SECONDS>=phase['phase_deadline']or Path(phase['closed_marker']).exists():
        raise ValueError('Read-only entry stage expired or closed')
    supervisor=Path(c['supervisor']);wrapper=Path(c['current_wrapper']['path'])
    # The bundle's reader wins over any earlier helper in the supervisor.
    sys.path[:0]=[str(Path(__file__).parent),str(supervisor),str(wrapper.parent)]
    z=importlib.import_module(wrapper.stem)
    if Path(z.__file__).resolve()!=wrapper.resolve()or z.D!=read(c['current_binding']):
        raise ValueError('Entry reader selected another actual core')
    initial=z.fresh()
    from static_entry_profile import PROFILE_ID as STATIC_PROFILE_ID
    geometry=(entry_geometry() if profile.get('profile_id')==STATIC_PROFILE_ID else
        importlib.import_module('loaded_witnessed_cycle'if profile['role']=='active'else'passive_current_input_p82_cycle26'))
    geometry.entry({a:initial['snapshot'][port]['state']['position']for a,port in[(1,'8081'),(2,'8082'),(3,'8088')]})
    native=initial['snapshot']['8088']['state']['native_position']
    if abs(native-(profile['anchor']*25/65535-12.5))>2*25/65535:
        raise ValueError('Entry C anchor differs from selected source')
    # Supplied origins are diagnostic only. The reader anchors stability to
    # its first actual80 result, and independently checks every raw80 read.
    origins={a:initial['snapshot'][port]['state']['position']for a,port in[(1,'8081'),(3,'8088')]}
    boundary_snapshot=None
    if profile.get('profile_id')==STATIC_PROFILE_ID:
        from paired_entry_boundaries import StaticPairedBoundaries
        boundary_snapshot=StaticPairedBoundaries(profile,phase,initial)
    import rclpy
    from disabled_entry_reference import collect
    destination=Path(c['output']);destination.parent.mkdir(parents=True,exist_ok=True)
    if destination.exists():raise ValueError('One entry capture only')
    rclpy.init()
    try:collect(destination,z.m,z.fresh,origins,boundary_snapshot=boundary_snapshot)
    finally:rclpy.shutdown()
    result=file_reference(destination/'RESULT.json')
    if read(result)['passed']is not True:raise ValueError('Actual paired reference did not pass')
    manifest=dict(runtime_profile=c['runtime_profile'],current_binding=c['current_binding'],
        owner_bundle=c['owner_bundle'],configuration=environment_reference('ENTRY_CONFIG'),
        result=result,software_fixture=False,read_only=True)
    z.m.write(destination/'ENTRY.json',manifest)
    print(json.dumps(file_reference(destination/'ENTRY.json')),flush=True)


if __name__=='__main__':run()
