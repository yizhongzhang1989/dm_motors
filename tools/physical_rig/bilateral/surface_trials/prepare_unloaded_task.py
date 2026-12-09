"""Prepare immutable entry/IDLE/trial data without motor or ROS operations."""
import math
from pathlib import Path
import time

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read,checked
from unloaded_task_context import environment_recipe,parent_recovery


def supervisor(runtime_build,role):
    checked(runtime_build)
    root=Path(runtime_build['path']).parent/role/'supervisor'
    files=[reference(p)for p in sorted(root.rglob('*.py'))]
    if not files:raise ValueError('Selected runtime has no supervisor sources')
    return str(root),files


def new_directory(path):
    path=Path(path).resolve()
    if path.exists():raise ValueError('New task data directory required')
    path.mkdir(parents=True)
    return path


def validate_scope(profile_ref,contract_ref,hardware):
    profile=read(profile_ref);phase=read(contract_ref)
    if type(hardware)is not bool:raise ValueError('Explicit hardware scope required')
    if hardware:
        if phase.get('hardware_admission')is not True or profile.get('provenance',{}).get('software_fixture'):
            raise ValueError('Software scope cannot prepare physical task')
        if not math.isfinite(phase['phase_deadline'])or time.monotonic()>=phase['phase_deadline']or Path(phase['closed_marker']).exists():
            raise ValueError('Closed/expired execution contract')
    return profile


def prepare_entry(*,output,profile_ref,current_wrapper,current_binding,execution_contract,
                  owner_bundle,runtime_build,base_environment,workspace,hardware_admission=False):
    profile=validate_scope(profile_ref,execution_contract,hardware_admission)
    workspace=Path(workspace).resolve()
    for ref in (current_wrapper,current_binding,owner_bundle,base_environment):checked(ref)
    sup,files=supervisor(runtime_build,profile['role'])
    root=new_directory(output)
    config=put(root/'ENTRY-CONFIG.json',dict(schema=1,runtime_profile=profile_ref,
        current_wrapper=current_wrapper,current_binding=current_binding,execution_contract=execution_contract,
        owner_bundle=owner_bundle,runtime_build=runtime_build,base_environment=base_environment,
        supervisor=sup,supervisor_files=files,validator=reference(workspace/'session315_transition001.py'),
        output=str(root/'capture'),hardware_admission=hardware_admission))
    env={k:v for k,v in read(base_environment).items()if not k.startswith('DM_UNLOADED_')}
    for kind,ref in [('PROFILE',profile_ref),('ENTRY_CONFIG',config)]:
        env['DM_UNLOADED_'+kind]=ref['path'];env['DM_UNLOADED_'+kind+'_SHA256']=ref['sha256']
    return put(root/'PREPARATION.json',dict(configuration=config,environment=put(root/'environment.json',env),
        command=['/usr/bin/python3','-B',str(Path(owner_bundle['path']).parent/'unloaded_entry_owner.py')],
        maximum_elapsed_seconds=read(owner_bundle).get('entry_maximum_seconds',30.),
        hardware_execution_started=False))


def prepare_base(*,task,output,profile_ref,current_wrapper,current_binding,execution_contract,
                 owner_bundle,runtime_build,base_environment,entry_reference,workspace,trial_id,
                 launch_pins=None,hardware_admission=False):
    profile=validate_scope(profile_ref,execution_contract,hardware_admission)
    if not trial_id or (profile['role']=='active')!=bool(launch_pins):raise ValueError('Task role/identity/pins differ')
    for ref in (current_wrapper,current_binding,owner_bundle,base_environment,entry_reference):checked(ref)
    entry=read(entry_reference)
    if (entry['runtime_profile']!=profile_ref or entry['current_binding']!=current_binding
            or entry['owner_bundle']!=owner_bundle or read(entry['result']).get('passed')is not True):
        raise ValueError('Entry does not belong to selected profile/core/reader')
    if hardware_admission and entry.get('software_fixture'):raise ValueError('Fixture entry cannot admit hardware')
    if launch_pins:checked(launch_pins)
    sup,files=supervisor(runtime_build,profile['role']);root=new_directory(task)
    output=Path(output).resolve()
    if output.exists():raise ValueError('Output already exists before IDLE/passive preparation')
    config=put(root/'TASK-CONFIG.json',dict(schema=1,role=profile['role'],trial_id=trial_id,
        runtime_profile=profile_ref,current_wrapper=current_wrapper,current_binding=current_binding,
        execution_contract=execution_contract,owner_bundle=owner_bundle,runtime_build=runtime_build,
        base_environment=base_environment,entry_reference=entry_reference,launch_pins=launch_pins,
        workspace=str(Path(workspace).resolve()),task_directory=str(root),output_directory=str(output),
        supervisor=sup,supervisor_files=files,hardware_admission=hardware_admission))
    env=put(root/'environment.json',environment_recipe(read(base_environment),profile_ref,config,launch_pins))
    return put(root/'BASE-PREPARATION.json',dict(configuration=config,environment=env,
        hardware_execution_started=False,final_execution_preparation_pending=True))


def bind_timing(task_ref,observer,qualification):
    c=read(task_ref);core=read(c['current_binding']);root=Path(c['task_directory'])
    if c['role']!='active':raise ValueError('Only active task uses thread timing observer')
    checked(observer);checked(qualification)
    if observer['sha256']!='958d3bd8549536fa2574a23b7d23db7ac6e6f44980f282f81d421b2b3adcdfa2':
        raise ValueError('Selected read-only timing observer differs')
    roles={'broker':core['broker_record']['identity']}
    roles.update({name:next(row['identity']for row in core['selected_driver_records']if '__ns:=/motor_'+str(a)in row['identity']['args'])for a,name in enumerate('ABC',1)})
    config=put(root/'THREAD-TIMING-CONFIG.json',dict(duration_s=50.,
        processes={k:{j:v[j]for j in('pid','start_ticks')}for k,v in roles.items()}))
    return put(root/'THREAD-TIMING-BINDING.json',dict(config=config,observer=observer,
        qualification=qualification,current_binding=c['current_binding'],runtime_profile=c['runtime_profile']))


def finalize(*,task_ref,recovery_preparation,recovery_checks,physical_invocation,
             validation,ingress_files=()):
    c=read(task_ref);root=Path(c['task_directory']);prepared=read(recovery_preparation)
    rc=read(prepared['configuration']);checks=read(recovery_checks);review=read(validation)
    parent=reference(root/'PARENT-CONFIG.json');parent_data=read(parent)
    if parent_recovery(parent_data,c['role'])!=recovery_checks:
        raise ValueError('Parent and final owner prepared different normal recovery')
    if (rc['purpose']!='restoration'or rc['runtime_profile']!=c['runtime_profile']
            or rc['current_binding']!=c['current_binding']or checks['plan']!=prepared['plan']
            or checks['bindings']!=prepared['bindings']):raise ValueError('Different task/core restoration selected')
    if c['hardware_admission']and (checks.get('passed')is not True or rc['hardware_admission']is not True):
        raise ValueError('Actual normal recovery has not passed preparation')
    if type(physical_invocation)is not int or physical_invocation<=0:raise ValueError('Positive physical invocation required')
    if review.get('passed')is not True or review.get('parent_config')!=parent or review.get('task_configuration')!=task_ref:
        raise ValueError('Actual complete-entry validation missing')
    if c['hardware_admission']and review.get('software_fixture'):raise ValueError('Fixture validation cannot admit physical task')
    profile=read(c['runtime_profile'])
    if c['role']=='active':
        if parent_data['plan']!=profile['plan']or parent_data['model_selection']!=profile['model_selection']:
            raise ValueError('Active parent differs from profile')
        pins=read(c['launch_pins'])
        if pins['recovery']!=recovery_checks:raise ValueError('IDLE launch pins prepared another recovery')
        extra=dict(controller_spawn=reference(root/'CONTROLLER-SPAWN003.json'),
                   thread_timing=reference(root/'THREAD-TIMING-BINDING.json'))
    else:
        if parent_data['runtime_profile']!=c['runtime_profile']:raise ValueError('Passive parent differs from profile')
        if read(prepared['plan'])['task_plan']!=reference(root/'TASK-SPEC.json'):
            raise ValueError('Passive normal recovery does not bind this exact specification')
        extra={}
    refs=[task_ref,parent,validation,recovery_preparation,recovery_checks]+list(ingress_files)+list(extra.values())
    for ref in refs:checked(ref)
    admission=put(root/'ROOT-ADMISSION001.json',dict(at=time.monotonic(),passed=True,hardware_admission=c['hardware_admission'],
        ingress_files=refs,software_fixture=not c['hardware_admission']))
    execution=put(root/'EXECUTION.json',dict(task_configuration=task_ref,parent_config=parent,admission=admission,
        recovery_preparation=recovery_preparation,recovery_checks=recovery_checks,
        physical_invocation=physical_invocation,**extra))
    owner=Path(c['owner_bundle']['path']).parent/('run_'+c['role']+'.py')
    return put(root/'EXECUTION-PREPARATION.json',dict(execution=execution,environment=reference(root/'environment.json'),
        command=['/usr/bin/python3','-B',str(owner),'--execution',execution['path'],'--execution-sha256',execution['sha256']],
        hardware_execution_started=False))
