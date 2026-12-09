"""One fresh coherent disabled check and the real owner prefix before counting."""
from pathlib import Path
import argparse,json,subprocess,sys,time
from workflow_common import admission,ref,read,put,HERE


def prepare(contract_reference):
    c,family,directory=admission(contract_reference);trial=directory/c['active_trial']
    from workflow_common import checked
    worker=family['scoring_preflight'];checked(worker)
    evaluation=ref(trial/'EVALUATION.json')
    command=['/usr/bin/python3','-B',worker['path'],'--evaluation',evaluation['path'],'--sha256',evaluation['sha256']]
    result=subprocess.run(command,env=read(trial/'task/environment.json'),capture_output=True,text=True,timeout=30)
    put(directory/'SCORING-LOADER-PREFLIGHT-RUN.json',dict(command=command,source=worker,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:raise RuntimeError('Actual pre-GO evaluation loader failed: '+result.stderr)
    proof=json.loads(result.stdout)
    if not proof['passed'] or proof['software_fixture'] or len(proof['roles'])!=6 or not proof['before_physical_intent']:
        raise ValueError('Actual complete evaluation preflight required')
    put(directory/'SCORING-LOADER-PREFLIGHT.json',proof)
    task=read(trial/'task/TASK-CONFIG.json')
    sys.path.insert(0,str(Path(task['owner_bundle']['path']).parent))
    import unloaded_task_context as context
    context.prepare_imports()
    owner_execution=ref(trial/'task/EXECUTION.json')
    outer_arguments=sys.argv
    try:
        sys.argv=[outer_arguments[0],'--execution',owner_execution['path'],
            '--execution-sha256',owner_execution['sha256']]
        context.execution()
    finally:
        sys.argv=outer_arguments
    observer=context.current_wrapper()
    from coherent_entry_snapshot import acquire
    fresh=acquire(observer.fresh,context.verify_entry,directory/'PREGO-COHERENT-ACQUISITION')
    put(directory/'MAIN-PREGO-FRESH.json',fresh)
    parent=read(trial/'task/PARENT-CONFIG.json');monitor=read(trial/'task/MONITOR-CONFIG.json')
    if (parent['monitor_config']!=ref(trial/'task/MONITOR-CONFIG.json')
            or monitor['active_duration_s']!=32. or monitor['max_total_duration_s']!=40.
            or monitor['max_process_duration_s']!=46.):raise ValueError('Original complete-cycle timing differs')
    put(directory/'PREGO-APPLIED-LIMITS.json',dict(passed=True,at=time.monotonic(),contract=contract_reference,
        parent=ref(trial/'task/PARENT-CONFIG.json'),monitor=ref(trial/'task/MONITOR-CONFIG.json'),
        limits=monitor['limits'],parameters=c['active_parameters'],readback=ref(trial/'task/IDLE-RESULT003.json'),
        active_duration_s=32.,max_total_duration_s=40.,max_process_duration_s=46.,release_observation_s=5.,hardware_admission=False))
    command=['/usr/bin/python3','-B',str(HERE/'main_prefix.py'),contract_reference['path']]
    result=subprocess.run(command,env=read(trial/'task/environment.json'),capture_output=True,text=True,timeout=30)
    put(directory/'MAIN-PREFIX-RUN.json',dict(command=command,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:raise RuntimeError('Actual owner prefix failed: '+result.stderr)
    value=json.loads(result.stdout)
    if not value['passed']:raise ValueError('Actual owner prefix did not pass')
    return put(directory/'MAIN-FULL-ROOT-PREFIX-REVIEW.json',value)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(prepare(dict(path=a.contract,sha256=a.sha256))))
