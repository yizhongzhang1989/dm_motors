"""One disabled transition and its independent finalizer, with owned-child receipts.

An observation timeout retains the same live child and never triggers a retry.
Restoration requires an exact terminal proof from the task owner. This command
does not launch a motion source or bilateral controller.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from preflight_unloaded_lifecycle import inspect
from unloaded_runtime_context import read, checked


def exited(identity):
    try:fields=Path('/proc',str(identity['pid']),'stat').read_text().rsplit(') ',1)[1].split()
    except (FileNotFoundError,ProcessLookupError):return True
    return fields[19]!=identity['start_ticks']or fields[0]in('Z','X')


def terminal_proof(ref,config):
    proof=read(ref)
    if proof.get('preparation_aborted')is True:
        from run_unloaded_preparation_abort import verify
        return verify(proof,config)
    if (proof.get('runtime_profile')!=config['runtime_profile']or proof.get('current_binding')!=config['current_binding']
            or proof.get('parent_exited')is not True or not proof.get('owned')and not proof.get('owner_run')):
        raise ValueError('Exact stopped and reaped task proof required before restoration')
    if not all(exited(item)for item in proof['owned']):raise ValueError('A task-owned process remains live')
    result=read(proof['result']);stop=read(proof['outer_stop'])
    if (result.get('parent_exited')is not True or stop.get('passed')is not True
            or result.get('runtime_profile')!=config['runtime_profile']
            or result.get('outer_stop')!=proof['outer_stop']or result.get('owned')!=proof['owned']):
        raise ValueError('Actual task exit and independent outer STOP did not pass')
    if proof.get('owner_run'):
        owner=read(proof['owner_run']);task=read(proof['task_configuration'])
        directory=Path(task['task_directory'])
        bundle=read(task['owner_bundle'])
        for item in bundle['files']:checked(item)
        program=reference(Path(task['owner_bundle']['path']).parent/('run_'+task['role']+'.py'))
        expected_command=['/usr/bin/python3','-B',program['path'],'--execution',str(directory/'EXECUTION.json'),
                          '--execution-sha256',reference(directory/'EXECUTION.json')['sha256']]
        if (owner.get('child_exit_confirmed')is not True or not owner['child_identity'].get('start_ticks')or not exited(owner['child_identity'])
                or owner.get('program')!=program or program not in bundle['files']or owner['command']!=expected_command
                or owner['environment']!=reference(directory/'environment.json')
                or owner['task_configuration']!=proof['task_configuration']
                or result.get('task_configuration')!=proof['task_configuration']
                or result.get('current_binding')!=config['current_binding']
                or result.get('parent_started')!=proof.get('parent_started')
                or task['runtime_profile']!=config['runtime_profile']or task['current_binding']!=config['current_binding']
                or proof['result']!=reference(directory/'ROOT-TRIAL-RESULT.json')
                or proof['parent_config']!=reference(directory/'PARENT-CONFIG.json')):
            raise ValueError('Exact outer task owner receipt differs or remains live')
    parent_config=read(proof['parent_config'])
    if proof.get('parent_started',True):
        if not proof.get('parent_spawn'):raise ValueError('Started parent has no witnessed identity')
        parent=read(proof['parent_spawn'])
        if result.get('parent_spawn')!=proof['parent_spawn']or not exited(parent):
            raise ValueError('Exact parent has not exited')
    elif (not proof.get('owner_run')or result.get('parent_started')is not False
            or proof.get('parent_spawn')is not None or result.get('parent_spawn')is not None
            or result.get('parent_returncode')is not None
            or (directory/'PARENT-SPAWN.json').exists()):
        raise ValueError('Unstarted parent requires exact closed-owner and outer STOP evidence')
    profile=read(config['runtime_profile'])
    if profile['role']=='active':
        if parent_config['model_selection']!=profile['model_selection']or parent_config['plan']!=profile['plan']:
            raise ValueError('Parent belongs to another active profile')
        retired=read(proof['controller_retired'])
        controller=read(parent_config['physical_launch'])['processes']['controller']
        if (retired.get('exited')is not True or not exited(retired['identity'])
                or any(retired['identity'][k]!=controller[k]for k in('pid','start_ticks'))):
            raise ValueError('Exact research controller has not retired')
    elif profile['role']=='positioning':
        from b_positioning_profile import terminal
        terminal(proof,config,parent_config,result)
    elif parent_config.get('runtime_profile')!=config['runtime_profile']:
        raise ValueError('Parent belongs to another passive profile')
    return proof


def observe(command,environment,root,name,warning_after):
    started=time.monotonic();root=Path(root)
    with (root/(name+'.stdout')).open('x')as stdout,(root/(name+'.stderr')).open('x')as stderr:
        child=subprocess.Popen(command,env=environment,stdin=subprocess.DEVNULL,stdout=stdout,stderr=stderr)
        try:
            fields=Path('/proc',str(child.pid),'stat').read_text().rsplit(') ',1)[1].split()
            identity=dict(pid=child.pid,start_ticks=fields[19])
        except FileNotFoundError:
            # A very short child can exit before /proc is sampled. Reap it;
            # never claim a witnessed start tick or relaunch it.
            child.wait();identity=dict(pid=child.pid,start_ticks=None)
        put(root/(name+'-SPAWN.json'),dict(at=started,identity=identity,command=command))
        print(json.dumps(dict(stage=name,event='spawned',identity=identity)),flush=True)
        warned=False
        while child.poll()is None:
            try:child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                if time.monotonic()-started>=warning_after and not warned:
                    put(root/(name+'-OBSERVATION-TIMEOUT.json'),dict(at=time.monotonic(),identity=identity,
                        child_still_live=True,no_restart=True,meaning='Observation continues on this exact child'))
                    print(json.dumps(dict(stage=name,event='still_observing_same_child',identity=identity)),flush=True)
                    warned=True
        child.wait()
    receipt=dict(command=command,started=started,finished=time.monotonic(),returncode=child.returncode,
        child_pid=child.pid,child_identity=identity,child_exit_confirmed=True,timeout=warned,
        stdout=reference(root/(name+'.stdout')),stderr=reference(root/(name+'.stderr')))
    return receipt


def run(preparation_ref,terminal_ref=None):
    prepared=read(preparation_ref);config=read(prepared['configuration'])
    root=Path(prepared['output']);transition=Path(config['paths']['transition'])
    if config['hardware_admission']is not True:raise ValueError('Software preparation cannot execute a transition')
    checks=read(reference(transition/'EXECUTION-CHECKS001.json'))
    if (checks.get('passed')is not True or checks.get('hardware_admission')is not True
            or checks['bindings']!=prepared['bindings']or checks['plan']!=prepared['plan']
            or checks['transition_source']!=prepared['transition_source']):
        raise ValueError('Exact actual lifecycle preparation is not admitted')
    environment=read(prepared['environment'])
    if dict(os.environ)!=environment:raise ValueError('Actual lifecycle owner environment differs')
    phase=read(config['execution_contract'])
    if config['purpose']=='startup':
        if time.monotonic()+210>=phase['phase_deadline']or Path(phase['closed_marker']).exists():
            raise ValueError('Startup lacks its bounded transition and audit reserve')
        if terminal_ref is not None:raise ValueError('Startup cannot consume a post-trial terminal proof')
    elif terminal_ref is None:
        raise ValueError('Restoration requires stopped-task proof')
    else:terminal_proof(terminal_ref,config)
    preflight=inspect(preparation_ref,after_stop=config['purpose']=='restoration')
    if not preflight['passed']:raise ValueError('Current lifecycle preflight failed')
    for path in (transition/'RESULT.json',Path(config['paths']['receipt']),Path(config['paths']['binding']),Path(config['paths']['wrapper'])):
        if path.exists():raise ValueError('One-attempt lifecycle output already exists: '+str(path))
    for ref in (prepared['transition_source'],prepared['finalizer_source']):checked(ref)
    bundle=read(config['lifecycle_bundle']);directory=Path(config['lifecycle_bundle']['path']).parent
    for kind,key in [('transition','transition_source'),('finalize','finalizer_source')]:
        expected=reference(directory/(config['purpose']+'_'+kind+'.py'))
        if prepared[key]!=expected or expected not in bundle['files']:
            raise ValueError('Lifecycle executable differs from the selected stable source bundle')
    put(root/'OWNER-INTENT.json',dict(at=time.monotonic(),pid=os.getpid(),preparation=preparation_ref,
        terminal_proof=terminal_ref,maximum_calls=1,automatic_retry=False))
    put(root/'OWNER-PREFLIGHT.json',preflight)
    command=['/usr/bin/python3','-B',prepared['transition_source']['path']]
    result=observe(command,environment,root,'transition',200.)
    put(config['paths']['receipt'],result)
    if result['returncode']!=0:raise RuntimeError('Disabled transition failed; no replacement attempt will be started')
    outcome=read(reference(transition/'RESULT.json'))
    if bool(outcome['success'])==bool(outcome['recovered']):raise ValueError('Transition has no unique verified final stage')
    finalizer=observe(['/usr/bin/python3','-B',prepared['finalizer_source']['path']],environment,root,'finalizer',30.)
    put(root/'FINALIZER-RUN.json',finalizer)
    if finalizer['returncode']!=0:raise RuntimeError('Independent disabled-transition audit failed')
    completed=reference(Path(config['paths']['binding'])/'COMPLETED.json')
    wrapper=reference(config['paths']['wrapper'])
    return dict(completed=completed,wrapper=wrapper,transition_result=reference(transition/'RESULT.json'),
        receipt=reference(config['paths']['receipt']),hardware_motion_started=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preparation',required=True)
    parser.add_argument('--preparation-sha256',required=True)
    parser.add_argument('--terminal-proof')
    parser.add_argument('--terminal-sha256')
    args=parser.parse_args()
    if bool(args.terminal_proof)!=bool(args.terminal_sha256):parser.error('Terminal path and digest must be supplied together')
    result=run(dict(path=args.preparation,sha256=args.preparation_sha256),
        dict(path=args.terminal_proof,sha256=args.terminal_sha256)if args.terminal_proof else None)
    print(json.dumps(result,allow_nan=False),flush=True)
