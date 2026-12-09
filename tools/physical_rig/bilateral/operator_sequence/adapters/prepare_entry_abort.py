"""Prepare original no-task restoration after a completed disabled startup."""
from pathlib import Path
import argparse,json,subprocess,sys
from workflow_common import admission,read,ref,put,module,startup_environment,HERE,WORKSPACE


def prepare(contract_reference):
    c,_,directory=admission(contract_reference,recovery=True);trial=directory/c['active_trial']
    if (trial/'task').exists() or (trial/'capture').exists():raise ValueError('Use exact task abort/STOP route')
    from prepare_unloaded_lifecycle import prepare
    from run_unloaded_lifecycle import observe
    cfg=read(trial/'startup/LIFECYCLE-CONFIG.json');wrapper=ref(cfg['paths']['wrapper'])
    sys.path.insert(0,str(WORKSPACE.parent))
    fresh=put(trial/'ENTRY-ABORT-FRESH.json',module('entry_abort_core',wrapper['path']).fresh())
    profile=ref(trial/'profile/PROFILE.json');binding=ref(trial/'startup/completed/COMPLETED.json')
    p=prepare(output=trial/'entry-abort-restoration',purpose='restoration',profile_ref=profile,
        task_plan=ref(trial/'profile/RESTORATION-TASK.json'),execution_contract=contract_reference,
        lifecycle_bundle=c['lifecycle_bundle'],runtime=Path(c['runtime_build']['path']).parent/'active',workspace=WORKSPACE,
        current_wrapper=wrapper,current_binding=binding,fresh=fresh,
        base_environment=read(startup_environment(trial,profile,binding)),
        binding_template=ref(WORKSPACE/'session1591-runtime-binding001/lifecycle-passive-restoration-fixture003/transition/BINDINGS.json'),hardware_admission=True)
    prep=put(trial/'entry-abort-restoration/PREPARATION.json',p)
    tooling=Path(c['selected_tooling'])
    result=subprocess.run(['/usr/bin/python3','-B',str(tooling/'preflight_unloaded_lifecycle.py'),prep['path']],
        env=read(p['environment']),capture_output=True,text=True,timeout=45)
    put(trial/'entry-abort-restoration/PRECHECK-RUN.json',dict(returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:raise RuntimeError('No-task restoration preflight failed')
    command=['/usr/bin/python3','-B',str(HERE/'restore_before_task.py'),'--preparation',prep['path'],'--preparation-sha256',prep['sha256']]
    result=observe(command,read(p['environment']),trial,'actual-entry-abort-restoration',220.)
    put(trial/'ACTUAL-ENTRY-ABORT-RESTORATION-RUN.json',result)
    if result['returncode']:raise RuntimeError('No-task ordinary restoration failed')
    return prep


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(prepare(dict(path=a.contract,sha256=a.sha256))))
