"""Observe and seal exact preparation cleanup for the normal core restorer."""
import argparse
import json
import os
from pathlib import Path

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read,checked
from unloaded_task_context import environment_recipe


def verify(proof,config):
    from run_unloaded_lifecycle import exited
    c=read(proof['task_configuration']);d=Path(c['task_directory']);bundle=read(c['owner_bundle'])
    if (proof.get('runtime_profile')!=config['runtime_profile']or proof.get('current_binding')!=config['current_binding']
            or c['runtime_profile']!=config['runtime_profile']or c['current_binding']!=config['current_binding']):
        raise ValueError('Preparation cleanup belongs to another task/core')
    for item in bundle['files']:checked(item)
    for name in ('PARENT-SPAWN.json','PHYSICAL-INTENT.json','ROOT-TRIAL-RESULT.json'):
        if (d/name).exists():raise ValueError('Preparation cleanup cannot replace a started trial terminal')
    program=reference(Path(c['owner_bundle']['path']).parent/'unloaded_preparation_abort.py')
    owner=read(proof['owner_run'])
    if (owner.get('child_exit_confirmed')is not True or not owner['child_identity'].get('start_ticks')
            or not exited(owner['child_identity'])or owner.get('returncode')!=0
            or owner['task_configuration']!=proof['task_configuration']or owner['program']!=program
            or program not in bundle['files']or owner['command']!=['/usr/bin/python3','-B',program['path']]
            or owner['environment']!=reference(d/'environment.json')):
        raise ValueError('Preparation cleanup owner has not exactly succeeded and exited')
    if proof['result']!=reference(d/'PREPARATION-ABORT-RESULT.json'):
        raise ValueError('Preparation cleanup result path differs')
    result=read(proof['result']);guard=read(reference(d/'ABORT-GUARD-INTENT.json'))
    if (result.get('passed')is not True or result.get('preparation_aborted')is not True
            or result['task_configuration']!=proof['task_configuration']
            or result['runtime_profile']!=config['runtime_profile']or result['current_binding']!=config['current_binding']
            or guard['task_configuration']!=proof['task_configuration']
            or result['preparation_owners']!=guard['preparation_owners']
            or result['outer_stop']!=proof['outer_stop']or read(proof['outer_stop']).get('passed')is not True
            or proof['outer_stop']!=reference(d/'PREPARATION-OUTER-STOP.json')):
        raise ValueError('Preparation cleanup lacks exact independent STOP/result')
    for ref in result['preparation_owners']:
        old=read(ref)
        if (old.get('child_exit_confirmed')is not True or not old['child_identity'].get('start_ticks')or not exited(old['child_identity'])
                or old['task_configuration']!=proof['task_configuration']
                or old['environment']!=reference(d/'environment.json')
                or old['program']not in bundle['files']):
            raise ValueError('An earlier preparation owner remains live')
    expected_owners=[reference(d/(stage+'-OWNER-RUN.json'))for stage in('IDLE','TRIAL')
        if (d/(stage+'-GUARD-INTENT.json')).exists()or(d/(stage+'-OWNER-INTENT.json')).exists()]
    if result['preparation_owners']!=expected_owners:
        raise ValueError('Preparation cleanup omitted an actual launcher')
    if result['controller_retired']!=reference(d/'PREPARATION-CONTROLLER-RETIRED.json'):
        raise ValueError('Preparation controller retirement path differs')
    retirement=read(result['controller_retired'])
    if retirement.get('exited')is not True:raise ValueError('Preparation controller retirement did not pass')
    spawn=d/'CONTROLLER-SPAWN003.json'
    if spawn.exists():
        expected=read(reference(spawn))['identity']
        if (c['role']!='active'or retirement['identity']!=expected or not exited(expected)
                or expected['program_sha256']!=read(c['runtime_profile'])['controller']['sha256']):
            raise ValueError('Exact preparation controller did not retire')
    elif retirement.get('no_owned_controller_spawn')is not True or retirement['identity']is not None:
        raise ValueError('Unwitnessed preparation controller')
    return proof


def run(task_ref,recovery_ref):
    from run_unloaded_lifecycle import observe,terminal_proof
    c=read(task_ref);d=Path(c['task_directory']);phase=read(c['execution_contract'])
    recovery=read(recovery_ref);config=read(recovery['configuration'])
    if c['hardware_admission']is not True or phase.get('hardware_admission')is not True:
        raise ValueError('Software preparation cannot execute cleanup')
    if (config['purpose']!='restoration'or config['runtime_profile']!=c['runtime_profile']
            or config['current_binding']!=c['current_binding']):raise ValueError('Cleanup recovery differs')
    environment=read(reference(d/'environment.json'))
    if environment!=dict(os.environ)or environment!=environment_recipe(read(c['base_environment']),c['runtime_profile'],task_ref,c.get('launch_pins')):
        raise ValueError('Actual preparation cleanup environment differs')
    program=reference(Path(c['owner_bundle']['path']).parent/'unloaded_preparation_abort.py')
    bundle=read(c['owner_bundle'])
    for item in bundle['files']:checked(item)
    if program not in bundle['files']:raise ValueError('Cleanup program is not selected')
    put(d/'ABORT-OWNER-INTENT.json',dict(task_configuration=task_ref,recovery=recovery_ref,maximum_calls=1,no_retry=True))
    receipt=observe(['/usr/bin/python3','-B',program['path']],environment,d,'abort-owner',20.)
    receipt.update(task_configuration=task_ref,program=program,environment=reference(d/'environment.json'))
    owner=put(d/'ABORT-OWNER-RUN.json',receipt)
    if receipt['returncode']!=0:raise RuntimeError('Preparation cleanup failed; restoration not admitted')
    result_ref=reference(d/'PREPARATION-ABORT-RESULT.json');result=read(result_ref)
    proof=dict(preparation_aborted=True,task_configuration=task_ref,runtime_profile=c['runtime_profile'],
        current_binding=c['current_binding'],result=result_ref,outer_stop=result['outer_stop'],owner_run=owner)
    candidate=put(d/'ABORT-TERMINAL-CANDIDATE.json',proof);terminal_proof(candidate,config)
    return put(d/'ABORT-TERMINAL.json',proof)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',required=True);parser.add_argument('--task-sha256',required=True)
    parser.add_argument('--recovery',required=True);parser.add_argument('--recovery-sha256',required=True)
    a=parser.parse_args()
    print(json.dumps(run(dict(path=a.task,sha256=a.task_sha256),dict(path=a.recovery,sha256=a.recovery_sha256))),flush=True)
