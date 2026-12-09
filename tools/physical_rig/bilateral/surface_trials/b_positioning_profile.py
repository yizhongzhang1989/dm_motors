"""Exact short B retreat scope, distinct from bilateral or passive C motion."""
import csv
import math
from pathlib import Path
from unloaded_runtime_context import read, checked

PROFILE_ID = 'b_outward24_disabled_restoration_v1'
SOURCE_SHA = '4a01249f33cfb624f807ffe3fbab2ce7266fbceb5547319660d54edddf65eb4e'
GEOMETRY_SHA = '807d055833c66c4e4c496635e7f8f192bf1312a3b03c9fa9fe32539a00249fb1'
REPLAY_SHA = '88f70eca0cdc0d5cc4b7dcf81a89b5a444146957ecc4ba159e255d56c42af61b'
BIN = 25 / 65535


def validate(profile, current_binding=None):
    if (profile.get('schema') != 1 or profile.get('profile_id') != PROFILE_ID
            or profile.get('role') != 'positioning' or profile.get('hardware_admission') is not False
            or 'plan' in profile or 'parameter_reference' in profile
            or type(profile.get('anchor')) is not int or not 0 <= profile['anchor'] < 65535):
        raise ValueError('Explicit B-only positioning profile required')
    for key in ('B_plan', 'B_source', 'source_geometry', 'retained_C_plan', 'compiled_replay'):
        checked(profile[key])
    if (profile['B_source']['sha256'] != SOURCE_SHA or profile['source_geometry']['sha256'] != GEOMETRY_SHA
            or profile['compiled_replay']['sha256'] != REPLAY_SHA):
        raise ValueError('Unselected short B retreat source or geometry')
    provenance=profile['provenance'];initial=read(provenance['fresh'])
    if (type(provenance.get('software_fixture')) is not bool
            or profile['anchor'] != round((initial['snapshot']['8088']['state']['native_position']+12.5)/BIN)):
        raise ValueError('Positioning fixture scope or retained C anchor differs')
    with Path(profile['B_plan']['path']).open() as stream:
        rows = list(csv.DictReader(stream))
    expected = [dict(time=str(t), axis='2', position='0.0', velocity='0.0', kp='0.0',
        kd=str(1638.5 * 5 / 4095), torque='0.0') for t in (0.0, 30.0)]
    if rows != expected:
        raise ValueError('Exact B-only two-row descriptor required')
    if profile['B_plan'] == profile['retained_C_plan']:
        raise ValueError('B source and retained broker C plan must be distinct')
    if current_binding is not None and read(current_binding)['C_plan'] != profile['retained_C_plan']:
        raise ValueError('Positioning must retain the actual broker C plan')
    return profile


def broker_C_plan(profile):
    if profile.get('role') == 'positioning':
        validate(profile)
        return profile['retained_C_plan']
    return profile['plan']


def validate_runtime(profile, runtime_reference, supervisor_files):
    runtime=read(runtime_reference)
    if ({Path(item['path']).name:item for item in runtime['files']} != supervisor_files
            or runtime.get('role')!='positioning' or runtime.get('passed') is not True):
        raise ValueError('B supervisor differs from its frozen runtime build')
    component=read(profile['source_component']);build=read(component['source_build'])
    if component.get('passed') is not True or build['binary']!=profile['B_source']:
        raise ValueError('B source component differs from the runtime profile')
    for item in runtime['files']:checked(item)
    for item in build['files']:
        checked(item)
        name=Path(item['path']).name
        if name.endswith('.py') and supervisor_files[name]['sha256']!=item['sha256']:
            raise ValueError('B runtime changed a verified source component: '+name)


def static_pose(initial, profile):
    from static_held_entry import derive, compare
    from passive_return_entry import native_state
    provenance = profile['provenance']
    original = read(provenance['static_entry'])
    if (original != derive(original['entry'], original['execution_contract'])
            or original['execution_contract'] != provenance['execution_contract']
            or original['software_fixture'] is not provenance['software_fixture']):
        raise ValueError('Positioning static reference or prospective contract differs')
    return compare(native_state(initial), original['frozen'])


def terminal(proof, config, parent, result):
    profile = validate(read(config['runtime_profile']), config['current_binding'])
    if (parent.get('runtime_profile') != config['runtime_profile']
            or parent.get('source_plan') != profile['B_plan']
            or parent.get('source_binary') != profile['B_source']
            or parent.get('retained_C_plan') != profile['retained_C_plan']
            or result.get('task_configuration') != proof.get('task_configuration')):
        raise ValueError('B positioning terminal belongs to another source, C plan or task')
