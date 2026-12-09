"""Prepare one exact B retreat and ordinary recovery, without ROS or motion."""
from pathlib import Path
import json
import re
import subprocess
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked
from unloaded_task_context import environment_recipe
from b_positioning_profile import PROFILE_ID, validate, static_pose, BIN


def prepare_profile(*, output, task_id, fresh, current_binding, execution_contract,
                    static_entry, source_component, software_fixture=False):
    component=read(source_component)
    if not component.get('passed') or component.get('hardware_admission') is not False:
        raise ValueError('Verified B source component required')
    build=read(component['source_build'])
    for item in build['files']:checked(item)
    directory=Path(build['binary']['path']).parent.parent
    bplan=Path(output).with_name('B-plan.csv')
    with bplan.open('x')as stream:
        stream.write('time,axis,position,velocity,kp,kd,torque\n')
        for t in (0.0,30.0):stream.write(f'{t},2,0.0,0.0,0.0,{1638.5*5/4095},0.0\n')
    initial=read(fresh);core=read(current_binding)
    p=dict(schema=1,profile_id=PROFILE_ID,role='positioning',task_id=task_id,
        B_plan=ref(bplan),B_source=build['binary'],source_component=source_component,
        compiled_replay=ref(directory/'build/actual_replay'),
        source_geometry=ref(directory/'source/directional_geometry.py'),retained_C_plan=core['C_plan'],
        anchor=round((initial['snapshot']['8088']['state']['native_position']+12.5)/BIN),hardware_admission=False,
        provenance=dict(fresh=fresh,static_entry=static_entry,execution_contract=execution_contract,software_fixture=software_fixture))
    validate(p,current_binding);static_pose(initial,p)
    return put(output,p)


def prepare_base(*, output, profile_ref, current_wrapper, current_binding, execution_contract,
                 owner_bundle, runtime_build, base_environment, workspace, hardware_admission=False):
    root=Path(output).resolve()
    if root.exists():raise ValueError('One new B positioning task directory required')
    profile=validate(read(profile_ref),current_binding);phase=read(execution_contract)
    if profile['provenance']['execution_contract']!=execution_contract:
        raise ValueError('B profile and task must share the prospective contract')
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,40}',profile['task_id']):raise ValueError('Safe positioning task identifier required')
    if hardware_admission and (phase.get('hardware_admission') is not True or profile['provenance'].get('software_fixture')):
        raise ValueError('Software positioning profile cannot prepare actual motion')
    for item in (current_wrapper,current_binding,owner_bundle,runtime_build,base_environment):checked(item)
    runtime=Path(runtime_build['path']).parent;supervisor=runtime/'positioning/supervisor'
    root.mkdir()
    # The retained parent and monitor each create their own role directory.
    # Their shared output parent must exist before either process is launched.
    (root/'workflow').mkdir()
    core=read(current_binding);fresh=read(profile['provenance']['fresh'])
    absolute={str(a):fresh['snapshot'][port]['state']['position']for a,port in [(1,'8081'),(2,'8082'),(3,'8088')]}
    native={str(a):fresh['snapshot'][port]['state']['native_position']for a,port in [(1,'8081'),(2,'8082'),(3,'8088')]}
    parent=put(root/'PARENT-CONFIG.json',dict(task=profile['task_id'],runtime_profile=profile_ref,
        source_plan=profile['B_plan'],source_binary=profile['B_source'],retained_C_plan=profile['retained_C_plan'],
        absolute=absolute,native=native,current_binding=current_binding,
        limits=dict(duration=30,travel=.04,positive_excursion=2*BIN,global_speed=.2,estimated_native_effort=.8,
            feedback_age=.020,broker_duration_ms=40000,broker_heartbeat_ms=20),A_C_disabled=True,
        native_B_P=0,native_B_D_code=1638,hardware_admission=hardware_admission))
    config=put(root/'TASK-CONFIG.json',dict(schema=1,role='positioning',trial_id=profile['task_id'],
        runtime_profile=profile_ref,current_wrapper=current_wrapper,current_binding=current_binding,
        execution_contract=execution_contract,owner_bundle=owner_bundle,runtime_build=runtime_build,
        base_environment=base_environment,workspace=str(Path(workspace).resolve()),tools=str(Path(__file__).parent),
        task_directory=str(root),output_directory=str(root/'workflow'),supervisor=str(supervisor),
        supervisor_files={p.name:ref(p)for p in sorted(supervisor.glob('*.py'))},hardware_admission=hardware_admission))
    env=put(root/'environment.json',environment_recipe(read(base_environment),profile_ref,config))
    source_id='b_retreat_'+profile['task_id']+'_'+profile_ref['sha256'][:8]
    wire=dict(epoch=core['epoch'],token=core['tokens']['/motor_2/motor_controller'],source_id=source_id,
        owner_id=source_id+'_owner',native=native,absolute=absolute,output=str(root/'workflow'),
        source_binary=profile['B_source']['path'],source_sha256=profile['B_source']['sha256'],plan=profile['B_plan']['path'],
        physical=True,hardware_admission=hardware_admission,expected_port='/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00')
    return put(root/'BASE-PREPARATION.json',dict(configuration=config,parent_config=parent,environment=env,
        wire=wire,hardware_execution_started=False))


def finalize(*, base_ref, recovery_preparation, recovery_checks, physical_invocation, ingress_files=()):
    base=read(base_ref);c=read(base['configuration']);root=Path(c['task_directory'])
    recovery=read(recovery_preparation);rc=read(recovery['configuration']);checks=read(recovery_checks)
    if (rc['purpose']!='restoration' or rc['runtime_profile']!=c['runtime_profile'] or rc['current_binding']!=c['current_binding']
            or rc['task_plan']!=base['parent_config'] or checks['plan']!=recovery['plan'] or checks['bindings']!=recovery['bindings']):
        raise ValueError('Exact B task/profile/core normal restoration required')
    if c['hardware_admission'] and (not checks.get('passed') or not rc['hardware_admission']):
        raise ValueError('Actual B normal restoration is not prepared')
    if type(physical_invocation)is not int or physical_invocation<=0:raise ValueError('Positive physical ordinal required')
    refs=[base['configuration'],base['parent_config'],c['runtime_profile'],c['owner_bundle'],c['runtime_build'],
          c['current_binding'],c['current_wrapper'],c['execution_contract'],recovery_preparation,recovery_checks,
          ref(Path(__file__).with_name('preflight_b_positioning_owner.py')),*ingress_files]
    refs+=list(c['supervisor_files'].values())+read(c['owner_bundle'])['files']
    for item in refs:checked(item)
    wire=put(root/'CONFIG.json',dict(base['wire'],reviewed_files=refs))
    admission=put(root/'ADMISSION.json',dict(passed=True,hardware_admission=c['hardware_admission'],
        software_fixture=not c['hardware_admission'],ingress_files=[*refs,wire,base['environment']]))
    execution=put(root/'EXECUTION.json',dict(task_configuration=base['configuration'],parent_config=base['parent_config'],
        admission=admission,recovery_preparation=recovery_preparation,recovery_checks=recovery_checks,physical_invocation=physical_invocation))
    preflight=Path(__file__).with_name('preflight_b_positioning_owner.py')
    result=subprocess.run(['/usr/bin/python3','-B',str(preflight),
        '--execution',execution['path'],'--execution-sha256',execution['sha256']],
        env=read(base['environment']),capture_output=True,text=True,timeout=40)
    review=put(root/'SELECTED-OWNER-PREFLIGHT.json',dict(program=ref(preflight),
        execution=execution,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:
        raise ValueError('Selected B owner rejected its saved entry; see '+review['path'])
    checked_result=json.loads(result.stdout)
    if (checked_result.get('passed') is not True or checked_result['task_configuration']!=base['configuration']
            or checked_result['owner_bundle']!=c['owner_bundle'] or checked_result.get('hardware_admission') is not False):
        raise ValueError('Selected B owner preflight result differs')
    return put(root/'EXECUTION-PREPARATION.json',dict(execution=execution,environment=base['environment'],
        command=['/usr/bin/python3','-B',str(Path(c['owner_bundle']['path']).parent/'run_positioning.py'),
                 '--execution',execution['path'],'--execution-sha256',execution['sha256']],
        selected_owner_preflight=review,hardware_execution_started=False))
