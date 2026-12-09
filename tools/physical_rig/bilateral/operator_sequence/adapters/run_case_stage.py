"""Execute a declared stage with the original owner, STOP and restoration."""
from pathlib import Path
import argparse,json
from workflow_common import admission,read,ref,put,checked,HERE,STATUS


def require_trial_success(trial):
    """Wrapper exit0 alone does not establish an actual owner/parent success."""
    trial=Path(trial);root=trial/'task'
    terminal=read(root/'TERMINAL.json');owner=read(root/'TRIAL-OWNER-RUN.json');result=read(root/'ROOT-TRIAL-RESULT.json')
    if (terminal['result']!=ref(root/'ROOT-TRIAL-RESULT.json')or terminal['owner_run']!=ref(root/'TRIAL-OWNER-RUN.json')
            or owner['returncode']!=0 or not owner['child_exit_confirmed']or owner['timeout']
            or not terminal['parent_started']or not terminal['parent_exited']or not all(i['exited']for i in terminal['owned'])
            or result['parent_returncode']!=0 or result['parent_timed_out']or result['problem']is not None
            or result['forced']or not result['execution_complete']):
        raise RuntimeError('Actual owner/parent failed; ordinary restoration completed, no next case')
    return dict(passed=True,terminal=ref(root/'TERMINAL.json'),owner=ref(root/'TRIAL-OWNER-RUN.json'),result=ref(root/'ROOT-TRIAL-RESULT.json'))


def run(contract_reference,stage):
    c,family,directory=admission(contract_reference,recovery=stage=='abort')
    trial=directory/c['active_trial'];tooling=Path(c['selected_tooling'])
    from run_unloaded_lifecycle import observe

    def lifecycle(purpose,terminal=None):
        prep=ref(trial/purpose/'PREPARATION.json');value=read(prep)
        command=['/usr/bin/python3','-B',str(tooling/'run_unloaded_lifecycle.py'),
            '--preparation',prep['path'],'--preparation-sha256',prep['sha256']]
        if terminal:command+=['--terminal-proof',terminal['path'],'--terminal-sha256',terminal['sha256']]
        result=observe(command,read(value['environment']),trial,'actual-'+purpose,220.)
        put(trial/('ACTUAL-'+purpose.upper()+'-RUN.json'),result)
        if result['returncode']:raise RuntimeError('Lifecycle failed: '+purpose)
        return result

    if stage=='startup':
        preflight=read(directory/'COUNTED-EXEC-PREFLIGHT.json')
        if not preflight['passed'] or preflight['contract'] != contract_reference:
            raise ValueError('Fresh-interpreter preparation check required before core startup')
        return lifecycle('startup')
    task=ref(trial/'task/TASK-CONFIG.json');env=read(trial/'task/environment.json')
    if stage=='abort':
        recovery=ref(trial/'restoration/PREPARATION.json')
        command=['/usr/bin/python3','-B',str(tooling/'run_unloaded_preparation_abort.py'),
            '--task',task['path'],'--task-sha256',task['sha256'],
            '--recovery',recovery['path'],'--recovery-sha256',recovery['sha256']]
        result=observe(command,env,trial,'actual-preparation-abort',40.)
        put(trial/'ACTUAL-PREPARATION-ABORT-RUN.json',result)
        if result['returncode']:raise RuntimeError('Original abort owner failed')
        return lifecycle('restoration',ref(trial/'task/ABORT-TERMINAL.json'))
    if stage not in ('idle','trial'):raise ValueError('Unknown stage')
    command=['/usr/bin/python3','-B',str(tooling/'run_unloaded_task.py'),
        '--task',task['path'],'--task-sha256',task['sha256'],'--stage',stage]
    if stage=='trial':
        claim=read(directory/'COUNTED-MAIN-INTENT.json');state=read(STATUS)
        if (claim['contract'] != contract_reference or claim['physical_invocation'] != state['physical_parent_invocations']
                or state['current_counted_intent'] != ref(directory/'COUNTED-MAIN-INTENT.json')
                or claim['execution'] != ref(trial/'task/EXECUTION.json')):
            raise ValueError('Exact single-use counted intent required')
        execution=ref(trial/'task/EXECUTION.json')
        command+=['--execution',execution['path'],'--execution-sha256',execution['sha256']]
        # Parent must inherit CPU15 eligibility; the separately bound observer
        # reserves CPU15 itself. Original parent RR1/CPU15 transition is retained.
        checked(c['taskset_program'])
        if c['ordinary_owner_cpus'] != '0-15':raise ValueError('Frozen ordinary owner CPU set required')
        command=[c['taskset_program']['path'],'-c',c['ordinary_owner_cpus'],*command]
    result=observe(command,env,trial,'actual-'+stage,150.)
    put(trial/('ACTUAL-'+stage.upper()+'-RUN.json'),result)
    if stage=='trial':
        if not (trial/'task/TERMINAL.json').exists():
            rejection=trial/'task/PREPARENT-REJECTION.json'
            if rejection.exists():
                r=read(rejection)
                if (r['task_configuration']!=task or not r['preparation_abort_required']
                        or any((trial/'task'/n).exists()for n in ('PHYSICAL-INTENT.json','PARENT-SPAWN.json'))):
                    raise RuntimeError('Invalid pre-parent rejection proof')
                raise RuntimeError('Pre-parent owner rejection; existing preparation-abort route required: '+str(rejection))
            raise RuntimeError('Owner terminal proof missing; ordinary restoration cannot be fabricated')
        # Original owner's terminal proof is mandatory even on protocol failure.
        lifecycle('restoration',ref(trial/'task/TERMINAL.json'))
        put(trial/'ACTUAL-OWNER-SUCCESS-REVIEW.json',require_trial_success(trial))
    if result['returncode']:raise RuntimeError('Actual task stage failed: '+stage)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True)
    p.add_argument('stage',choices=['startup','idle','trial','abort']);a=p.parse_args()
    print(json.dumps(run(dict(path=a.contract,sha256=a.sha256),a.stage)))
