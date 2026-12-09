"""One retained B-only motion with counted entry, STOP, recovery and raw audit."""
from pathlib import Path
import argparse,json,os,subprocess,sys,time
from positioning_dispatch import select
from workflow_common import read,ref,put,checked,module,STATUS,WORKSPACE
from operator_cancellation import require_running
Q=Path(__file__).resolve().parent


def selected(contract_reference):
    c,entry,build=select(contract_reference)
    require_running(c['phase_directory'])
    if c['hardware_admission'] is not True or c.get('software_fixture') is not False:
        raise ValueError('Software positioning task cannot execute')
    if (c['maximum_physical_calls']!=1 or c['maximum_B_calls']!=1 or c['maximum_AC_calls']!=0
            or c['actual_maximum_AB_calls']!=0 or c['maximum_controller_startups']!=0
            or c['maximum_AB_calls']!=entry['legacy_static_AB_allowance'] or c['automatic_retry']is not False):
        raise ValueError('One B-role call only; no controller or bilateral invocation')
    if (Path(c['closed_marker']).exists() or time.monotonic()>=c['preparation_deadline']
            or time.monotonic()+600>=c['phase_deadline']):raise ValueError('Positioning phase expired or closed')
    state=read(STATUS)
    if (not state['work_in_progress'] or state['active_phase']!=c['phase_directory']
            or not state['normal_restoration_complete'] or not state['all_axes_disabled']
            or state['current_binding']!=c['current_binding'] or state['current_wrapper']!=c['current_wrapper']):
        raise ValueError('Actual current stopped core differs')
    if dict(os.environ)!=read(c['current_environment']):raise ValueError('Exact current helper environment required')
    if entry['requires_negative_chain'] and 'positioning_chain'not in c:raise ValueError('Original negative route chain required')
    sequence=read(c['sequence_plan']);root=Path(c['sequence_plan']['path']).parent
    if (sequence.get('hardware_admission') is not True or sequence.get('software_fixture') is not False
            or str(root)!=c['phase_directory'] or (root/'SEQUENCE-FAILURE.json').exists()
            or any(c[k]!=sequence[k]for k in ('phase_start','phase_deadline','preparation_deadline'))):
        raise ValueError('Exact open sequence clock required for B operation')
    from sequence_budget import validate
    validate(c['resource_reservation'],c['sequence_plan'],'B',c['B_trial'])
    return c,entry,build,Path(c['segment_directory'])


def fresh(c):
    observer=module('positioning_actual_core',checked(c['current_wrapper']))
    if observer.D!=read(c['current_binding']):raise ValueError('Positioning observer/core mismatch')
    return observer.fresh()


def geometry(entry,key,snapshot):
    b=snapshot['snapshot']['8082']['state'];absolute,native=b['position'],b['native_position']
    upper=-328.99126610741183-absolute;lower=absolute+334.6834718193886
    admits={'positive_short':-.001<=upper<=.005,'positive_long':.002<=upper<=.030,'positive_mid_outward200':.095<=upper<=.110,
        'positive_outward24':-.001<=upper<=.005,'positive_near24':.330<=upper<=.360,
        'positive_return_coarse':upper>.90,'positive_return_fine':.77<=upper<=.85,
        'positive_return_bridge':.400<=upper<=.55,'positive_return_free200':.330<=upper<=.345,
        'positive_free200':.300<=upper<=.400,'negative_lower_outward24':.008<=lower<=.012,'negative_coarse':lower>.90,
        'negative_fine':.725<=lower<=.90,'negative_bridge':.400<=lower<=.575,
        'negative_near_intermediate_debounced_brake':.330<=lower<=.345,
        'negative_near_recovery_debounced_brake':.150<=lower<=.175,
        'negative_near_short_reentry_debounced_brake':-334.6834718193886+.040<=absolute<=-334.6834718193886+.055}
    if not admits.get(key,False):raise ValueError('Fresh pose cannot enter selected retained B geometry')
    # Original source geometry additionally checks native/absolute travel reserve.
    module('retained_positioning_geometry',checked(entry['geometry'])).entry(absolute,native)
    return dict(upper_clearance=upper,lower_clearance=lower)


def retained_profile(c,**arguments):
    from prepare_b_positioning_task import prepare_profile
    if c['positioning_key'] in ('positive_short','positive_long'):
        arguments['predecessor_review']=c.get('predecessor_review')
    return prepare_profile(**arguments)


def prepare(contract_reference):
    c,entry,build,directory=selected(contract_reference)
    if (directory/'PROFILE.json').exists():raise ValueError('Positioning preparation is single use')
    directory.mkdir(exist_ok=True)
    snapshot=fresh(c);geometry(entry,c['positioning_key'],snapshot)
    fr=put(directory/'INITIAL-FRESH.json',snapshot)
    from prepare_b_positioning_task import prepare_base,finalize
    from prepare_unloaded_lifecycle import prepare as lifecycle
    static=ref(c['static_entry_path'])
    if c.get('initial_resume_policy'):
        from initial_positioning import admit,compare_original
        admit(c['initial_resume_policy'],dict(current_binding=c['current_binding']),snapshot)
        put(directory/'INITIAL-RESUME-PREPARE-REVIEW.json',compare_original(c['initial_resume_policy'],snapshot,new_static=static))
    profile=retained_profile(c,output=directory/'PROFILE.json',task_id=c['B_trial'],fresh=fr,
        current_binding=c['current_binding'],execution_contract=contract_reference,static_entry=static,
        source_component=build['source_component'],software_fixture=False)
    base=prepare_base(output=directory/'task',profile_ref=profile,current_wrapper=c['current_wrapper'],
        current_binding=c['current_binding'],execution_contract=contract_reference,owner_bundle=build['owner'],
        runtime_build=build['runtime'],base_environment=c['current_environment'],workspace=WORKSPACE,hardware_admission=True)
    prep=lifecycle(output=directory/'restoration',purpose='restoration',profile_ref=profile,
        task_plan=read(base)['parent_config'],execution_contract=contract_reference,lifecycle_bundle=build['lifecycle'],
        runtime=Path(build['runtime']['path']).parent/'positioning',workspace=WORKSPACE,
        current_wrapper=c['current_wrapper'],current_binding=c['current_binding'],fresh=fr,
        base_environment=read(c['current_environment']),binding_template=read(c['current_preparation'])['bindings'],hardware_admission=True)
    prepared=put(directory/'restoration/PREPARATION.json',prep)
    result=subprocess.run(['/usr/bin/python3','-B',str(Path(entry['tooling'])/'preflight_unloaded_lifecycle.py'),prepared['path']],
        env=read(prep['environment']),capture_output=True,text=True,timeout=45)
    put(directory/'restoration/PRECHECK-RUN.json',dict(returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:raise RuntimeError('Actual B restoration preflight failed: '+result.stderr)
    return finalize(base_ref=base,recovery_preparation=prepared,recovery_checks=ref(directory/'restoration/transition/EXECUTION-CHECKS001.json'),
        physical_invocation=c['B_physical_invocation'],ingress_files=[contract_reference,static,c['positioning_packages'],c['positioning_build'],ref(__file__),ref(Q/'positioning_dispatch.py'),*c['source_refs']])


def prefix(contract_reference):
    c,entry,build,directory=selected(contract_reference)
    worker=ref(WORKSPACE/'session1886-current-long-release-validation001/B-root-prefix.py')
    if worker!=c['root_prefix_worker']:raise ValueError('Exact retained root-prefix worker required')
    execution=ref(directory/'task/EXECUTION.json')
    command=['/usr/bin/python3','-B',worker['path'],'--execution',execution['path'],'--execution-sha256',execution['sha256']]
    result=subprocess.run(command,env=read(directory/'task/environment.json'),capture_output=True,text=True,timeout=30)
    put(directory/'ROOT-PREFIX-RUN.json',dict(command=command,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:raise RuntimeError('Actual selected B root prefix rejected: '+result.stderr)
    value=json.loads(result.stdout)
    if not value['passed'] or not value['before_ros_init'] or value['live_reads']!=0 or value['source_calls']!=0:
        raise ValueError('Exact selected B prefix did not pass')
    value.update(contract=contract_reference,worker=worker,execution=execution,before_count=True)
    return put(directory/'ROOT-PREFIX-REVIEW.json',value)


def require_root_complete(terminal_reference):
    root=read(read(terminal_reference)['result'])
    if not root['full_protocol_complete'] or root['parent_returncode']!=0 or root['wire_issues']:
        raise RuntimeError('B root protocol failed after ordinary restoration: '+json.dumps({k:root.get(k)for k in ('parent_returncode','full_protocol_complete','wire_issues','parent_problem','workflow_problem')}))
    return root


def run(contract_reference):
    c,entry,build,directory=selected(contract_reference)
    proof=read(directory/'ROOT-PREFIX-REVIEW.json');execution=ref(directory/'task/EXECUTION.json');task=ref(directory/'task/TASK-CONFIG.json')
    if proof['contract']!=contract_reference or proof['execution']!=execution or not proof['passed'] or not proof['before_count']:
        raise ValueError('Current prepared root prefix required before counting')
    if read(execution)['physical_invocation']!=c['B_physical_invocation'] or read(task)['execution_contract']!=contract_reference:
        raise ValueError('Prepared positioning identity differs')
    require_running(c['phase_directory'])
    before=ref(STATUS);state=read(before);number=c['B_physical_invocation']
    if (type(number)is not int or state['physical_parent_invocations']!=number-1
            or state['physical_motion_invocations']!=number-1):raise ValueError('Next actual physical ordinal required')
    current=fresh(c);geometry(entry,c['positioning_key'],current)
    if c.get('initial_resume_policy'):
        from initial_positioning import admit,compare_original
        put(directory/'INITIAL-RESUME-BEFORE-COUNT.json',admit(c['initial_resume_policy'],state,current))
    intent=put(directory/'COUNTED-INTENT.json',dict(at=time.monotonic(),source=ref(__file__),contract=contract_reference,
        physical_invocation=number,trial=c['B_trial'],automatic_retry=False,maximum_calls=1,actual_AB_calls=0))
    state.update(active_trial=c['B_trial'],active_task='One retained B positioning and ordinary restoration',
        physical_parent_invocations=number,physical_motion_invocations=number,all_axes_disabled=False,
        normal_restoration_complete=False,current_counted_intent=intent)
    if ref(STATUS)!=before:raise ValueError('Concurrent count update')
    tmp=STATUS.with_name(STATUS.name+'.sequence-B-count.tmp');tmp.write_text(json.dumps(state,indent=2,ensure_ascii=False)+'\n');os.replace(tmp,STATUS)
    from run_unloaded_lifecycle import observe
    common=['/usr/bin/python3','-B',str(Q/'positioning_dispatch.py')]
    selector=['--contract',contract_reference['path'],'--sha256',contract_reference['sha256']]
    command=[*common,'task',*selector,'--task',task['path'],'--task-sha256',task['sha256'],
        '--stage','trial','--execution',execution['path'],'--execution-sha256',execution['sha256']]
    result=observe(command,read(directory/'task/environment.json'),directory,'actual-trial',150.)
    put(directory/'ACTUAL-TRIAL-RUN.json',result)
    terminal=ref(directory/'task/TERMINAL.json');prep=ref(directory/'restoration/PREPARATION.json')
    command=[*common,'lifecycle',*selector,'--preparation',prep['path'],'--preparation-sha256',prep['sha256'],
        '--terminal-proof',terminal['path'],'--terminal-sha256',terminal['sha256']]
    restored=observe(command,read(read(prep)['environment']),directory,'actual-restoration',220.)
    restoration=put(directory/'ACTUAL-RESTORATION-RUN.json',restored)
    if restored['returncode']:raise RuntimeError('Ordinary B restoration failed; no next segment')
    prepared=read(prep);config=read(prepared['configuration']);wrapper=ref(config['paths']['wrapper'])
    binding=ref(Path(config['paths']['binding'])/'COMPLETED.json')
    current=fresh(dict(current_wrapper=wrapper,current_binding=binding))
    fr=put(directory/'POST-RESTORE-FRESH.json',current)
    for port in ['8081','8082','8088']:
        value=current['snapshot'][port]['state']
        if value['phase']!=0 or value['status']!=0 or value['active_source'] or value['target_active']:
            raise ValueError('Restored axis is not source-free disabled')
    hw=put(directory/'FINAL-HARDWARE.json',dict(passed=True,current_binding=binding,current_wrapper=wrapper,fresh=fr,
        normal_restoration=restoration,all_axes_disabled=True,full_usability_qualified=False))
    state=read(STATUS)
    if state['physical_parent_invocations']!=number or state['active_phase']!=c['phase_directory']:
        raise ValueError('Current state changed during positioning')
    state.update(current_hardware=hw,current_core=binding,current_binding=binding,current_wrapper=wrapper,
        current_preparation=prep,current_environment=prepared['environment'],current_configuration=prepared['configuration'],
        normal_restoration=restoration,normal_restoration_complete=True,current_ordinary_core_restored=True,
        all_axes_disabled=True,active_trial=None,active_task='Audit retained B positioning')
    tmp=STATUS.with_name(STATUS.name+'.sequence-B-restored.tmp');tmp.write_text(json.dumps(state,indent=2,ensure_ascii=False)+'\n');os.replace(tmp,STATUS)
    if result['returncode']:raise RuntimeError('B task failed after ordinary restoration; no next segment')
    require_root_complete(terminal)
    from audit_b_positioning import audit
    review=audit(task_reference=task,terminal_reference=terminal,restoration_preparation=prep,
        completed_reference=binding,fresh_reference=fr,output=directory/'independent-audit')
    if read(review).get('passed')is not True:raise ValueError('Independent positioning raw audit failed')
    if c.get('initial_resume_policy'):
        put(directory/'INITIAL-RESUME-FINAL-DRIFT.json',compare_original(c['initial_resume_policy'],current))
    return review


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=['prepare','prefix','run'])
    p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(globals()[a.action](dict(path=a.contract,sha256=a.sha256))))
