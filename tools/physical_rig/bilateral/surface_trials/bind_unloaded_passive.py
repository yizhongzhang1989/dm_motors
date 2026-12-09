"""Bind passive task data in two stages without ROS or process operations.

The immutable specification precedes recovery preparation. The final review
then references that specification and its exact prepared recovery, avoiding
the mutable INITIAL metadata dependency which broke a previous restoration.
"""
import csv
import math
from pathlib import Path
from build_unloaded_runtime import reference
from prepare_unloaded_profile import put, validate_task_environment
from unloaded_runtime_context import read, checked, BOUNDED_RETURN_ID
from free_burden_start_reverse26 import POSITION_BIN


def specification(*, task, runtime, profile_ref, template, snapshot_ref,
                  source_environment, native_entry, output, session,origin_positions=None):
    task, runtime = Path(task), Path(runtime)
    profile = read(profile_ref)
    if profile['role'] != 'passive':raise ValueError('Passive profile required')
    validate_task_environment(source_environment,profile_ref)
    snapshot = read(snapshot_ref);config = read(template)
    config.pop('execution_review',None)
    if profile['profile_id'] == BOUNDED_RETURN_ID:
        config['source_binary'] = read(profile['source_bundle'])['source_binary']
    supervisor = runtime/'supervisor'
    config['software'] = {str(p.relative_to(supervisor)):reference(p)
                          for p in sorted(supervisor.rglob('*.py'))}
    for key in ('source_binary','raw_rx','raw_tx','source_receiver_launcher'):checked(config[key])
    checked(source_environment)
    config.update(runtime_profile=profile_ref, plan=profile['plan'], source_environment=source_environment,
        raw_reader=reference(supervisor/'ac_raw_capture.py'), output=str(Path(output).resolve()),
        a_source=session+'_Aread', c_source=session+'_C', stop_sources=[session+'_Pstop',session+'_Mstop'])
    for axis,identity in config['identities'].items():
        state=snapshot['states'][axis]
        config['identities'][axis]={k:state[k]for k in identity}
    if origin_positions is None:
        config['origins']={a:snapshot['feedback'][a]['position']for a in ('1','2','3')}
    else:
        if (set(origin_positions)!={'1','2','3'}or not all(math.isfinite(v)for v in origin_positions.values())
                or any(abs(origin_positions[a]-snapshot['states'][a]['position'])>2*POSITION_BIN for a in origin_positions)):
            raise ValueError('Explicit actual disabled state origins differ')
        config['origins']=dict(origin_positions)
    config['native_entry']=native_entry
    bus=snapshot['bus'];tokens=dict(zip(bus['client_names'],bus['client_tokens']))
    config['bus_identity']=dict(epoch=bus['epoch'],observer_dropped=bus['observer_dropped'],
        clients=[dict(axis=a,name=f'/motor_{a}/motor_controller',token=tokens[f'/motor_{a}/motor_controller'])for a in(1,2,3)])
    config['C_token']=tokens['/motor_3/motor_controller']
    old=snapshot['controllers']['legacy']
    config['legacy_witness']={k:old[k]for k in config['legacy_witness']}
    with Path(profile['plan']['path']).open() as stream:
        # Targets use bin centres; MIT encoding truncates, it does not round.
        codes=[int((float(row['position'])+12.5)/POSITION_BIN)for row in csv.DictReader(stream)]
    config['c_position_codes']=[min(codes),max(codes)]
    return put(task/'TASK-SPEC.json',config)


def finalize(*,task,spec_ref,recovery_checks,compatibility,qualifications,current,
             root_scripts,actual_owner,preparation_deadline,source_plan_preflight):
    task=Path(task);config=read(spec_ref);recovery=read(recovery_checks)
    if recovery.get('passed') is not True:raise ValueError('Normal recovery is not prepared')
    for key in ('transition_source','tests','bindings','plan'):checked(recovery[key])
    if read(recovery['plan'])['task_plan']!=spec_ref:raise ValueError('Recovery belongs to another task specification')
    compatible=read(compatibility)
    if compatible.get('passed') is not True or compatible['physical_software']!=config['software']:
        raise ValueError('Current passive software compatibility missing')
    if not math.isfinite(preparation_deadline):raise ValueError('Finite preparation deadline required')
    for ref in list(qualifications.values())+list(root_scripts)+[actual_owner,source_plan_preflight]:checked(ref)
    for key in ('current_wrapper','current_binding','manifest'):checked(current[key])
    review=dict(hardware_admission=True,maximum_calls=1,preparation_deadline=preparation_deadline,
        task_spec=spec_ref,software=config['software'],recovery_checks=recovery_checks,compatibility=compatibility,
        source_plan_preflight=source_plan_preflight,actual_owner=actual_owner,
        root_scripts={r['path']:r for r in root_scripts},
        root_commands=[['/usr/bin/python3','-B',r['path']]for r in root_scripts],**qualifications,**current)
    config['execution_review']=put(task/'EXECUTION-REVIEW.json',review)
    result=put(task/'PARENT-CONFIG.json',config)
    put(task/'BINDING-INPUTS.json',dict(spec=spec_ref,review=config['execution_review'],
        actual_live_validation_pending=True,hardware_execution_started=False))
    return result
