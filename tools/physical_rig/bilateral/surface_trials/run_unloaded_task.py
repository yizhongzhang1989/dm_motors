"""Observe one IDLE/trial owner; seal its exact exit for disabled restoration.

No retries. The retained trial owner enforces the physical timeout and STOP;
this observer waits for that same process through observation timeouts.
"""
import argparse
import json
import os
from pathlib import Path
import time

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from run_unloaded_lifecycle import observe,exited,terminal_proof
from unloaded_runtime_context import read,checked
from unloaded_task_context import environment_recipe


def seal(task_ref,receipt_ref,execution_ref):
    c=read(task_ref);root=Path(c['task_directory']);receipt=read(receipt_ref);execution=read(execution_ref)
    if execution['task_configuration']!=task_ref:raise ValueError('Terminal execution differs from task')
    result_ref=reference(root/'ROOT-TRIAL-RESULT.json');result=read(result_ref)
    if receipt['task_configuration']!=task_ref or receipt.get('child_exit_confirmed')is not True or not exited(receipt['child_identity']):
        raise ValueError('Exact outer task owner has not exited')
    parent_config=reference(root/'PARENT-CONFIG.json')
    if execution['parent_config']!=parent_config:raise ValueError('Terminal parent changed')
    proof=dict(runtime_profile=c['runtime_profile'],current_binding=c['current_binding'],
        task_configuration=task_ref,result=result_ref,outer_stop=result['outer_stop'],
        parent_exited=result['parent_exited'],parent_started=result['parent_started'],
        parent_spawn=result['parent_spawn'],parent_config=parent_config,owned=result['owned'],owner_run=receipt_ref)
    if c['role']=='active':proof['controller_retired']=reference(root/'CONTROLLER-RETIRED.json')
    config=read(read(execution['recovery_preparation'])['configuration'])
    # Validate in memory through the same restoration checker before sealing.
    ref=put(root/'TERMINAL-CANDIDATE.json',proof)
    terminal_proof(ref,config)
    return put(root/'TERMINAL.json',proof)


def run(task_ref,stage,execution_ref=None):
    c=read(task_ref);root=Path(c['task_directory']);phase=read(c['execution_contract'])
    if c['hardware_admission']is not True or phase.get('hardware_admission')is not True:
        raise ValueError('Software task owner cannot execute')
    if stage not in('idle','trial')or stage=='idle'and c['role']!='active':raise ValueError('Invalid task stage')
    if time.monotonic()+(170 if stage=='idle'else 150)>=phase['phase_deadline']or Path(phase['closed_marker']).exists():
        raise ValueError('Task execution phase closed or expired')
    environment=read(reference(root/'environment.json'))
    expected=environment_recipe(read(c['base_environment']),c['runtime_profile'],task_ref,c.get('launch_pins'))
    if dict(os.environ)!=environment or environment!=expected:raise ValueError('Actual owner environment differs')
    bundle=read(c['owner_bundle']);directory=Path(c['owner_bundle']['path']).parent
    name='launch_idle.py'if stage=='idle'else'run_'+c['role']+'.py'
    program=reference(directory/name)
    if program not in bundle['files']:raise ValueError('Owner program is not in selected bundle')
    for ref in bundle['files']:checked(ref)
    command=['/usr/bin/python3','-B',program['path']]
    if stage=='trial':
        if execution_ref is None or read(execution_ref)['task_configuration']!=task_ref:raise ValueError('Final execution reference required')
        command+=['--execution',execution_ref['path'],'--execution-sha256',execution_ref['sha256']]
    elif execution_ref is not None:raise ValueError('IDLE stage cannot consume trial execution')
    put(root/(stage.upper()+'-OWNER-INTENT.json'),dict(task_configuration=task_ref,program=program,
        environment=reference(root/'environment.json'),maximum_calls=1,automatic_retry=False))
    receipt=observe(command,environment,root,stage+'-owner',30 if stage=='idle'else 120)
    receipt.update(task_configuration=task_ref,program=program,environment=reference(root/'environment.json'))
    receipt_ref=put(root/(stage.upper()+'-OWNER-RUN.json'),receipt)
    if stage=='idle':
        if receipt['returncode']!=0 or read(reference(root/'IDLE-RESULT003.json'))['passed']is not True:
            raise RuntimeError('IDLE owner failed; no replacement controller will start')
        return dict(receipt=receipt_ref,controller_spawn=reference(root/'CONTROLLER-SPAWN003.json'))
    # Even a failed trial may restore after exact STOP and process closure.
    # If failure occurred before a terminal result, retain the receipt and
    # refuse restoration instead of inventing a STOP/exit record.
    return dict(receipt=receipt_ref,terminal=seal(task_ref,receipt_ref,execution_ref),
                trial_returncode=receipt['returncode'])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',required=True);parser.add_argument('--task-sha256',required=True)
    parser.add_argument('--stage',choices=['idle','trial'],required=True)
    parser.add_argument('--execution');parser.add_argument('--execution-sha256')
    args=parser.parse_args()
    if bool(args.execution)!=bool(args.execution_sha256):parser.error('Execution path and digest required together')
    print(json.dumps(run(dict(path=args.task,sha256=args.task_sha256),args.stage,
        dict(path=args.execution,sha256=args.execution_sha256)if args.execution else None)),flush=True)
