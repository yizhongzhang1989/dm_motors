"""One prepared contact case through scoring and closure, with failure cleanup.

Positioning is a distinct counted operation. This entry never invents a route,
retries a failed case, or credits a prospective/synthetic observation.
"""
from pathlib import Path
import argparse,json,os,subprocess,sys,time,traceback

PREPARATION=Path(__file__).resolve().parent
sys.path.insert(0,str(PREPARATION/'adapters'))
from workflow_common import admission,selection,ref,read,put,checked,module,HERE,STATUS
from counted_exec_preflight import run as check_exec
from work_sequence_metrics import capture
from startup_outcome import classify,require_candidate,acknowledged_rollback
from operator_cancellation import require_running


def selected(contract_reference):
    c,f,d=admission(contract_reference)
    sequence=read(c['sequence_plan'])
    if sequence['case_driver']!=ref(__file__) or sequence['work_metric']!=ref(PREPARATION/'work_sequence_metrics.py'):
        raise ValueError('Exact prospective driver and metric required')
    manifest=read(sequence['execution_adapter'])
    if manifest['family_packages']!=c['family_packages'] or manifest['sequence_requests']!=c['sequence_requests']:
        raise ValueError('Selected adapter manifest differs')
    for item in manifest['files']:checked(item)
    if (d/'CASE-OWNER-INTENT.json').exists():raise ValueError('Case driver is single use')
    return c,f,d


def load_native_auditor(contract):
    """Resolve only the frozen current file; family paths and module cache cannot select it."""
    sequence = read(contract['sequence_plan'])
    package = read(sequence['execution_package'])
    expected = (PREPARATION/'native_center_reserve_review.py').resolve()
    matches = [r for r in package['files'] if r['path'] == str(expected)]
    if len(matches) != 1:
        raise ValueError('One exact current native audit file pin required')
    selected = matches[0]
    auditor = module('selected_current_native_audit', checked(selected))
    if ref(auditor.__file__) != selected or auditor.CONSUMER_REFERENCE != contract['controller_replay']:
        raise ValueError('Selected native auditor and actual consumer identity differ')
    return auditor


def run(contract_reference):
    c,family,directory=selected(contract_reference);trial=directory/c['active_trial']
    native_auditor=load_native_auditor(c)  # Before intent, child launch or motion.
    root=Path(c['sequence_plan']['path']).parent
    require_running(root)
    intent=put(directory/'CASE-OWNER-INTENT.json',dict(at=time.monotonic(),source=ref(__file__),contract=contract_reference,
        maximum_main_calls=1,automatic_retry=False))
    stage_name='before-static'

    def child(script,arguments,name,environment,*,recovery=False):
        if not recovery:require_running(root)
        program=ref(HERE/script)
        if program not in c['source_refs']:raise ValueError('Unpinned case stage')
        command=['/usr/bin/python3','-B',program['path'],'--contract',contract_reference['path'],
            '--sha256',contract_reference['sha256'],*arguments]
        from run_unloaded_lifecycle import observe
        value=observe(command,read(environment),directory,'driver-'+name,250.)
        receipt=put(directory/('DRIVER-'+name.upper()+'-RUN.json'),value)
        if value['returncode']:raise RuntimeError('Case stage failed: '+name+'; '+receipt['path'])
        return receipt

    def synchronize(purpose):
        env=ref(trial/purpose/'helper-environment.json')
        return child('sync_core.py',[purpose],'sync-'+purpose,env,recovery=True)

    def cleanup():
        """One existing cleanup route; no repeated core transition or main call."""
        if (trial/'ACTUAL-RESTORATION-RUN.json').exists():
            if read(trial/'ACTUAL-RESTORATION-RUN.json')['returncode']==0:
                if not (directory/'DRIVER-SYNC-RESTORATION-RUN.json').exists():synchronize('restoration')
                return 'already-restored'
            raise RuntimeError('Existing restoration failed; no replacement attempt')
        if not (trial/'startup/completed/COMPLETED.json').exists():
            return 'no-completed-startup; original lifecycle owns any rollback'
        startup=classify(trial,contract_reference)
        if startup['kind']=='disabled_startup_rollback':
            if not (directory/'DRIVER-SYNC-STARTUP-RUN.json').exists():synchronize('startup')
            if acknowledged_rollback(trial,contract_reference,read(STATUS)):
                return 'startup-already-recovered; no entry or extra restoration'
            raise RuntimeError('Recovered startup acknowledgement missing; no guessed transition')
        if (trial/'restoration/OWNER-INTENT.json').exists():
            raise RuntimeError('Existing restoration attempt must not be repeated')
        if (trial/'task/TERMINAL.json').exists():
            from run_unloaded_lifecycle import observe
            prep=ref(trial/'restoration/PREPARATION.json');terminal=ref(trial/'task/TERMINAL.json')
            command=['/usr/bin/python3','-B',str(Path(c['selected_tooling'])/'run_unloaded_lifecycle.py'),
                '--preparation',prep['path'],'--preparation-sha256',prep['sha256'],
                '--terminal-proof',terminal['path'],'--terminal-sha256',terminal['sha256']]
            value=observe(command,read(read(prep)['environment']),trial,'actual-restoration',220.)
            put(trial/'ACTUAL-RESTORATION-RUN.json',value)
            if value['returncode']:raise RuntimeError('Terminal-proof restoration failed')
            synchronize('restoration');return 'terminal-proof-restoration'
        if (trial/'task/TASK-CONFIG.json').exists():
            child('run_case_stage.py',['abort'],'cleanup-abort',ref(trial/'task/environment.json'),recovery=True)
            synchronize('restoration');return 'task-preparation-abort'
        if (trial/'task').exists() or (trial/'capture').exists():
            raise RuntimeError('Partial task layout; preserve stopped core and inspect, no guessed cleanup')
        child('prepare_entry_abort.py',[],'cleanup-before-task',ref(trial/'startup/helper-environment.json'),recovery=True)
        synchronize('entry-abort-restoration');return 'before-task-restoration'

    try:
        stage_name='static'
        child('prepare_static.py',[],'static',c['initial_environment'])
        stage_name='profile'
        child('stage_contact.py',['profile'],'profile',c['initial_environment'])
        stage_name='fresh-exec'
        check_exec(contract_reference,read(c['initial_environment']),directory/'COUNTED-EXEC-PREFLIGHT.json')
        stage_name='startup'
        child('run_case_stage.py',['startup'],'startup',c['initial_environment'])
        synchronize('startup')
        require_candidate(classify(trial,contract_reference))
        stage_name='entry'
        child('stage_contact.py',['entry'],'entry',ref(trial/'startup/helper-environment.json'))
        stage_name='idle'
        child('run_case_stage.py',['idle'],'idle',ref(trial/'task/environment.json'))
        stage_name='binding'
        child('stage_contact.py',['binding'],'binding',ref(trial/'task/environment.json'))
        stage_name='prego'
        child('prepare_prego.py',[],'prego',ref(trial/'task/environment.json'))
        stage_name='counted-trial'
        child('case_execution.py',['--execute'],'trial',ref(trial/'task/environment.json'))
        synchronize('restoration')
        stage_name='scoring'
        child('score_case.py',[],'scoring',ref(trial/'task/environment.json'))
        performance=ref(trial/'WORK-SEQUENCE-PERFORMANCE.json')
        if not read(performance)['passed']:raise ValueError('Performance did not pass')
        metrics=capture(trial)
        metric_ref=put(trial/'WORK-SEQUENCE-METRICS.json',metrics)
        if not metrics['temperatures_passed']:raise ValueError('Temperature limit reached')
        branch_review=native_auditor.evaluate(trial)
        closed=put(directory/'CASE-CLOSED.json',dict(passed=True,at=time.monotonic(),contract=contract_reference,
            owner_intent=intent,performance=performance,metrics=metric_ref,native_center_reserve_review=branch_review,physical_invocation=c['active_physical_invocation'],
            normal_restoration_complete=True,all_axes_disabled=True,representative_credit=0,sequence_credit=1,
            lightness_pair_credit=0,damping_comparison_credit=0,goal_complete=False))
        put(directory/'CLOSED.json',dict(passed=True,case_result=closed,automatic_retry=False))
        before=ref(STATUS);state=read(before)
        if (state['active_phase']!=str(root) or state['physical_parent_invocations']!=c['active_physical_invocation']
                or not state['normal_restoration_complete'] or not state['all_axes_disabled']):
            raise ValueError('Final current state/count differs')
        state.update(current_work_sequence_case=c['case_index']+1,current_work_sequence_case_result=closed,
            performance_scoring_pending=False,active_trial=None,active_task='Prepare next declared work-sequence entry')
        if ref(STATUS)!=before:raise ValueError('Concurrent final status update')
        tmp=STATUS.with_name(STATUS.name+'.workflow-case-close.tmp')
        with tmp.open('x')as stream:json.dump(state,stream,indent=2,ensure_ascii=False);stream.write('\n')
        os.replace(tmp,STATUS)
        return closed
    except BaseException as error:
        problem=traceback.format_exc()
        try:cleanup_result=cleanup()
        except BaseException:cleanup_result=traceback.format_exc()
        failure=put(directory/'CASE-FAILURE.json',dict(at=time.monotonic(),source=ref(__file__),contract=contract_reference,
            stage=stage_name,error=repr(error),traceback=problem,cleanup=cleanup_result,automatic_retry=False,
            next_case_admitted=False,goal_complete=False))
        if not (root/'SEQUENCE-FAILURE.json').exists():put(root/'SEQUENCE-FAILURE.json',dict(failed_case=failure,stop_on_first_failure=True))
        raise


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(run(dict(path=a.contract,sha256=a.sha256))))
