"""One counted complete-cycle invocation, preserving all earlier evidence."""
from pathlib import Path
import argparse, hashlib, json, os, sys, time
from operator_cancellation import require_running
from workflow_common import admission, selection, ordinal, count_state, startup_environment, checked, read, ref, put, HERE, STATUS


def live_identity(value):
    proc=Path('/proc',str(value['pid']))
    fields=(proc/'stat').read_text().rsplit(') ',1)[1].split()
    if (fields[0] in ('Z','X') or fields[19] != str(value['start_ticks'])
            or (proc/'cmdline').read_bytes().split(b'\0')[:-1] != [x.encode() for x in value['args']]
            or hashlib.sha256((proc/'exe').read_bytes()).hexdigest() != value['program_sha256']):
        raise ValueError('Live process identity differs')


def validate_actual(contract_reference):
    c,family,directory=admission(contract_reference)
    number=ordinal(c);trial=directory/c['active_trial'];taskdir=trial/'task'
    if any(p.exists() for p in [directory/'COUNTED-MAIN-INTENT.json',trial/'ACTUAL-TRIAL-RUN.json',taskdir/'PHYSICAL-INTENT.json']):
        raise ValueError('Case already attempted; no retry')
    execution=read(taskdir/'EXECUTION.json');task=read(taskdir/'TASK-CONFIG.json')
    profile=read(trial/'profile/PROFILE.json');permit=read(execution['admission']);score=read(trial/'SCORING-BINDING-REVIEW.json')
    if (execution['physical_invocation'] != number or execution['task_configuration'] != ref(taskdir/'TASK-CONFIG.json')
            or task['runtime_profile'] != ref(trial/'profile/PROFILE.json') or task['role'] != 'active'
            or profile['task_id'] != c['active_trial'] or profile['profile_id'] != family['profile_id']
            or profile['parameter_reference'] != c['active_parameters']
            or profile['provenance'].get('operating_parameters') != c['operating_parameters']):
        raise ValueError('Actual prepared profile/task/parameters differ')
    if (profile['provenance'].get('software_fixture') or permit['software_fixture']
            or permit['passed'] is not True or permit['hardware_admission'] is not True
            or not score['passed'] or not score['at'] < permit['at']):
        raise ValueError('Prospective actual admission required')
    for item in [ref(trial/'SCORING-BINDING-REVIEW.json'),*score['admission_inputs'],c['family_packages'],c['sequence_requests']]:
        if item not in permit['ingress_files']:raise ValueError('Missing prospective scorer/sequence ingress')
    for item in permit['ingress_files']:checked(item)
    if score['current_controller'] != c['controller'] or score['evaluation'] != ref(trial/'EVALUATION.json'):
        raise ValueError('Current scoring/controller differs')
    core=read(task['current_binding'])
    startup_environment(trial,task['runtime_profile'],task['current_binding'])
    if core['general_bilateral_supervision'] != dict(timeout_ms=20,duration_ms=40000):
        raise ValueError('Original ordinary40s supervision required')
    for identity in core['core']:live_identity(identity)
    for record in [core['broker_record'],*core['selected_driver_records']]:
        maps=Path('/proc',str(record['identity']['pid']),'maps').read_text()
        for path,digest in record['loaded_libraries'].items():
            checked(dict(path=path,sha256=digest))
            if path not in maps:raise ValueError('Selected core library is not mapped')
    spawn=read(taskdir/'CONTROLLER-SPAWN003.json');idle=read(taskdir/'IDLE-RESULT003.json')
    live_identity(spawn['identity'])
    if ref(Path('/proc',str(spawn['identity']['pid']),'exe').resolve()) != c['controller']:
        raise ValueError('Actual controller binary differs')
    if (not idle['passed'] or not idle['no_start'] or not idle['no_enable'] or idle['unexpected_tx']
            or idle['controller_returncode'] is not None or len(idle['actual_parameters']) != 60
            or any(idle['actual_parameters'][k] != v for k,v in read(c['active_parameters']).items())):
        raise ValueError('Full disabled parameter readback required')
    prefix=read(directory/'MAIN-FULL-ROOT-PREFIX-REVIEW.json')
    if (prefix.get('passed') is not True or prefix['execution_contract'] != contract_reference
            or prefix['worker'] != ref(HERE/'main_prefix.py') or prefix['task'] != ref(taskdir/'TASK-CONFIG.json')
            or prefix['before_counted_GO'] is not True or prefix['live_reads'] != 0 or prefix['ROS_initialized'] is not False):
        raise ValueError('Exact actual owner prefix must pass before count')
    state=read(STATUS)
    if state['current_binding'] != task['current_binding']:
        raise ValueError('Status is not synchronized to actual startup')
    count_state(state,c)
    return dict(passed=True,at=time.monotonic(),ordinal=number,execution=ref(taskdir/'EXECUTION.json'),
        actual_core=task['current_binding'],profile=task['runtime_profile'],actual_parameters_checked=True,
        actual_controller_identity_checked=True,physical_publication_proven=False)


def count_and_execute(contract_reference):
    before=ref(STATUS);state=read(before)
    value=validate_actual(contract_reference)
    c,_,directory=selection(contract_reference)
    require_running(Path(c['sequence_plan']['path']).parent)
    after=count_state(state,c)
    claim=put(directory/'COUNTED-MAIN-INTENT.json',dict(at=time.monotonic(),source=ref(__file__),
        contract=contract_reference,trial=c['active_trial'],physical_invocation=value['ordinal'],
        execution=value['execution'],validation=value,automatic_retry=False,
        representative_credit=0,physical_publication_proven=False))
    if ref(STATUS) != before:raise ValueError('Concurrent status update; counted intent cannot be retried')
    after['current_counted_intent']=claim
    temporary=STATUS.with_name(STATUS.name+'.workflow-count.tmp')
    with temporary.open('x') as stream:json.dump(after,stream,indent=2,ensure_ascii=False);stream.write('\n')
    os.replace(temporary,STATUS)
    command=['/usr/bin/python3','-B',str(HERE/'run_case_stage.py'),'--contract',contract_reference['path'],
        '--sha256',contract_reference['sha256'],'trial']
    os.execv(command[0],command)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True)
    p.add_argument('--execute',action='store_true');a=p.parse_args();r=dict(path=a.contract,sha256=a.sha256)
    if a.execute:count_and_execute(r)
    else:print(json.dumps(validate_actual(r)))
