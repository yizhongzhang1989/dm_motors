"""Synchronize current status only to an actually completed disabled core."""
from pathlib import Path
import argparse,json,os,sys
from workflow_common import selection,read,ref,put,module,STATUS,WORKSPACE
from case_execution import live_identity
from startup_outcome import classify


def ordinary_inventory(trial,purpose,binding,wrapper,fresh_reference):
    """Bind the actual restored core before any later performance scoring."""
    from run_unloaded_lifecycle import exited
    if purpose not in ('restoration','entry-abort-restoration'):
        raise ValueError('Ordinary restoration inventory requires restoration purpose')
    result_reference=ref(trial/('ACTUAL-'+purpose.upper()+'-RUN.json'))
    result=read(result_reference);prepared_reference=ref(trial/purpose/'PREPARATION.json')
    prepared=read(prepared_reference);cfg_reference=ref(trial/purpose/'LIFECYCLE-CONFIG.json')
    cfg=read(cfg_reference);core=read(binding);audit_reference=ref(trial/purpose/'completed/AUDIT.json');audit=read(audit_reference)
    command=result['command']
    if (result['returncode']!=0 or not result['child_exit_confirmed'] or not exited(result['child_identity'])
            or prepared['configuration']!=cfg_reference or cfg['purpose']!='restoration'
            or binding!=ref(trial/purpose/'completed/COMPLETED.json')
            or binding!=ref(Path(cfg['paths']['binding'])/'COMPLETED.json')
            or wrapper!=ref(cfg['paths']['wrapper']) or core['receipt']!=ref(cfg['paths']['receipt'])
            or not core['completed'] or not core['no_enable_requested']
            or command[command.index('--preparation')+1]!=prepared_reference['path']
            or command[command.index('--preparation-sha256')+1]!=prepared_reference['sha256']
            or not audit['passed'] or not audit['all_ABC_actual_disabled']
            or audit['observed_enable_frames']!=0 or audit['observed_force_frames']!=0):
        raise ValueError('Exact successful disabled restoration receipt and binding required')
    fresh=read(fresh_reference)
    if fresh['checked_at']<result['finished']:raise ValueError('Fresh inspection precedes restoration completion')
    for port in ['8081','8082','8088']:
        x=fresh['snapshot'][port];v=x['state']
        if (not x['connected'] or not v['ready'] or not v['feedback_fresh'] or not v['absolute_position_valid']
                or v['status']!=0 or v['phase']!=0 or v['active_source'] or v['target_active'] or v['task_active']):
            raise ValueError('Restored core inventory requires fresh disabled source-free axes')
    return dict(passed=True,current_binding=binding,current_wrapper=wrapper,current_preparation=prepared_reference,
        normal_restoration=result_reference,restoration_kind='normal_restoration',restoration_audit=audit_reference,
        fresh=fresh_reference,source=ref(__file__),all_axes_disabled=True,ordinary_core_restored=True,
        performance_credit=False,scope='Actual restored core inventory only; independent of trial performance outcome.')


def sync(contract_reference,purpose):
    c,_,directory=selection(contract_reference);trial=directory/c['active_trial']
    if c['software_fixture'] or c['hardware_admission'] is not True:raise ValueError('Software case cannot update actual core status')
    if purpose not in ('startup','restoration','entry-abort-restoration'):raise ValueError('Unknown core lifecycle')
    result=read(trial/('ACTUAL-'+purpose.upper()+'-RUN.json'))
    if result['returncode']!=0 or not result['child_exit_confirmed']:raise ValueError('Core lifecycle did not complete')
    cfg=read(trial/purpose/'LIFECYCLE-CONFIG.json');binding=ref(trial/purpose/'completed/COMPLETED.json');core=read(binding)
    if not core['completed'] or not core['no_enable_requested']:raise ValueError('Disabled completed core required')
    outcome=classify(trial,contract_reference) if purpose=='startup' else None
    rollback=outcome is not None and outcome['kind']=='disabled_startup_rollback'
    if rollback:
        from run_unloaded_lifecycle import exited
        transition=read(core['transition'])
        if (not exited(result['child_identity'])
                or not all(exited(row['identity']) for row in transition['retired'])):
            raise ValueError('Startup owner or retired process still present')
    for identity in core['core']:live_identity(identity)
    sys.path.insert(0,str(WORKSPACE.parent));wrapper=ref(cfg['paths']['wrapper'])
    fresh=module('sync_actual_core',wrapper['path']).fresh()
    for port in ['8081','8082','8088']:
        s=fresh['snapshot'][port]['state']
        if (s['status']!=0 or s['phase']!=0 or s['active_source'] or s['target_active'] or s['task_active']
                or not s['ready'] or not s['feedback_fresh']):
            raise ValueError('Actual core is not source-free disabled')
    fresh_reference=put(trial/(purpose.upper()+'-SYNC-FRESH.json'),fresh)
    before=ref(STATUS);state=read(before)
    if state['active_phase']!=str(Path(c['sequence_plan']['path']).parent):raise ValueError('Wrong active sequence')
    normal=purpose!='startup' or rollback
    state.update(current_binding=binding,current_core=binding,current_wrapper=wrapper,
        current_preparation=ref(trial/purpose/'PREPARATION.json'),current_environment=ref(trial/purpose/'helper-environment.json'),
        current_configuration=ref(trial/purpose/'LIFECYCLE-CONFIG.json'),current_core_qualified=True,
        all_axes_disabled=True,source_free=True,current_ordinary_core_restored=normal,
        normal_restoration_complete=normal,normal_restoration_verified=normal)
    if rollback:
        review=put(trial/'STARTUP-ROLLBACK-REVIEW.json',dict(outcome,
            source=ref(__file__),current_fresh=fresh,retired_processes_exited=True,live_core_verified=True))
        inventory=put(trial/'STARTUP-ROLLBACK-INVENTORY.json',dict(passed=True,
            current_binding=binding,current_wrapper=wrapper,current_preparation=state['current_preparation'],
            normal_restoration=outcome['actual_startup_run'],restoration_kind='disabled_startup_rollback',
            rollback_review=review,fresh=fresh,all_axes_disabled=True,ordinary_core_restored=True))
        state.update(current_disabled_startup_rollback=review,current_restoration_kind='disabled_startup_rollback',
            current_hardware=inventory,current_inventory=inventory,hardware_admission=False,
            current_targeted_execution_ready=False,current_work_sequence_execution_ready=False,
            performance_scoring_pending=False,active_trial=None)
    else:
        state.pop('current_disabled_startup_rollback',None)
        state['current_restoration_kind']='ordinary_restoration' if normal else 'candidate_startup'
    if normal:state['normal_restoration']=ref(trial/('ACTUAL-'+purpose.upper()+'-RUN.json'))
    if normal and not rollback:
        inventory=put(trial/(purpose.upper()+'-SYNC-INVENTORY.json'),
            ordinary_inventory(trial,purpose,binding,wrapper,fresh_reference))
        state.update(current_hardware=inventory,current_inventory=inventory,disabled_evidence=inventory,final_hardware_check=inventory)
    if outcome:
        put(trial/'STARTUP-OUTCOME-REVIEW.json',dict(outcome,live_core_verified=True))
    if ref(STATUS)!=before:raise ValueError('Concurrent status update')
    tmp=STATUS.with_name(STATUS.name+'.workflow-sync.tmp')
    with tmp.open('x')as stream:json.dump(state,stream,indent=2,ensure_ascii=False);stream.write('\n')
    os.replace(tmp,STATUS)
    return dict(passed=True,binding=binding,all_axes_disabled=True,normal_restoration_complete=normal,
                startup_outcome=outcome['kind'] if outcome else None)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True)
    p.add_argument('purpose',choices=['startup','restoration','entry-abort-restoration']);a=p.parse_args()
    print(json.dumps(sync(dict(path=a.contract,sha256=a.sha256),a.purpose)))
