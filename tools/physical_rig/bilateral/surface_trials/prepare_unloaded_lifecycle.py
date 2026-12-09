"""Prepare current disabled-core transition data without starting any process.

This consumes current read-only observations. Physical use additionally requires
the original live preflight, one-attempt admission and independent raw audit.
"""
import ast
import copy
from pathlib import Path
import yaml

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put, task_environment
from unloaded_runtime_context import read, checked


def local_import_closure(entries,roots):
    pending=[Path(p)for p in entries];seen={}
    while pending:
        path=pending.pop().resolve()
        if path in seen:continue
        seen[path]=reference(path)
        for node in ast.walk(ast.parse(path.read_text())):
            names=([node.module]if isinstance(node,ast.ImportFrom)and node.module else
                   [a.name for a in node.names]if isinstance(node,ast.Import)else [])
            for name in names:
                for root in [path.parent,*roots]:
                    candidate=Path(root)/(name.replace('.','/')+'.py')
                    if candidate.is_file():pending.append(candidate);break
    return list(seen.values())


def prepare(*,output,purpose,profile_ref,task_plan,execution_contract,lifecycle_bundle,
            runtime,workspace,current_wrapper,current_binding,fresh,base_environment,
            binding_template,hardware_admission=False):
    output,runtime,workspace=Path(output),Path(runtime),Path(workspace)
    if purpose not in('startup','restoration')or output.exists():
        raise ValueError('New directory and explicit startup/restoration purpose required')
    profile=read(profile_ref);current=read(current_binding);calibration=read(fresh)
    from b_positioning_profile import broker_C_plan, validate as validate_B
    selected_C_plan=broker_C_plan(profile)
    if profile['role']=='positioning':
        validate_B(profile,current_binding)
        if purpose!='restoration':raise ValueError('B positioning has no startup transition')
    if read(task_plan).get('runtime_profile')!=profile_ref:
        raise ValueError('Immutable task must bind this exact profile')
    phase=read(execution_contract);bundle=read(lifecycle_bundle);template=read(binding_template)
    checked(current_wrapper)
    if profile['role']!=runtime.name:raise ValueError('Runtime role/profile mismatch')
    if hardware_admission and phase.get('hardware_admission')is not True:
        raise ValueError('Execution contract does not admit hardware')
    if current.get('completed')is not True or current.get('no_enable_requested')is not True:
        raise ValueError('Current qualified disabled core required')
    checked(current['manifest'])
    supervisor=runtime/'supervisor';lifecycle=Path(lifecycle_bundle['path']).parent
    output.mkdir();preparation=output/'parameters';preparation.mkdir();transition=output/'transition';transition.mkdir()
    # Existing read-only core wrappers import their support modules from N.
    # Preserve that directory and use a unique data-derived module name.
    wrapper=workspace.parent/('root_unloaded_'+profile_ref['sha256'][:16]+'_'+purpose+'_ABC_native_observer_support.py')
    paths=dict(transition=str(transition),binding=str(output/'completed'),wrapper=str(wrapper),
        receipt=str(output/'TRANSITION-RUN.json'),pending_manifest=str(Path(current['manifest']['path']).with_name(output.name+'.pending.json')))
    modules={k:reference(lifecycle/n)for k,n in [('rate','rtkit_budget.py'),
             ('candidate_scheduling','candidate_scheduling.py'),('normal_scheduling','normal_scheduling.py')]}
    config=dict(schema=1,purpose=purpose,runtime_profile=profile_ref,task_plan=task_plan,
        execution_contract=execution_contract,workspace=str(workspace),supervisor=str(supervisor),paths=paths,
        current_wrapper=current_wrapper,current_binding=current_binding,runtime_build=reference(runtime.parent/'BUILD.json'),
        lifecycle_bundle=lifecycle_bundle,modules=modules,
        supervisor_files={str(p.relative_to(supervisor)):reference(p)for p in sorted(supervisor.rglob('*.py'))},
        hardware_admission=hardware_admission)
    config_ref=put(output/'LIFECYCLE-CONFIG.json',config)
    environment=task_environment(base_environment,profile_ref)
    environment.update(DM_UNLOADED_LIFECYCLE_CONFIG=config_ref['path'],DM_UNLOADED_LIFECYCLE_CONFIG_SHA256=config_ref['sha256'])
    for key in ('LD_PRELOAD','DM_MOTOR_ASYNC_RX','DM_GAP_RANGE_SCOPE','RMW_FASTRTPS_PUBLICATION_MODE'):
        if environment.get(key):raise ValueError('Unreviewed helper environment: '+key)
    environment['ROS_LOG_DIR']=str(output/'helper-logs')
    environment_ref=put(output/'helper-environment.json',environment)
    records={'broker':current['broker_record'],**{name:next(r for r in current['selected_driver_records']
             if '__ns:=/motor_'+str(a)in r['identity']['args'])for a,name in enumerate('ABC',1)}}
    rows=[];transports={};libraries={}
    for name,record in records.items():
        old=record['identity'];checked(record['parameters'])
        parameters=yaml.safe_load(Path(record['parameters']['path']).read_text())
        values=next(iter(parameters.values()))['ros__parameters']
        if name=='broker':
            values.update(physical_fixed_c_endpoint=True,private_fixed_c_endpoint=False,private_bounded_wire_rx=False,
                fixed_c_endpoint_plan_sha256=selected_C_plan['sha256'],serial_receive_worker=True)
        else:values['physical_fault_observation']=True
        parameter_path=preparation/(name+'.yaml')
        with parameter_path.open('x')as stream:stream.write(yaml.safe_dump(parameters,sort_keys=False))
        old_env=current['core_environments'][str(old['pid'])];environment=read(old_env)
        environment['ROS_LOG_DIR']=str(preparation/(name+'-ros-logs'))
        env_ref=put(preparation/(name+'-environment.json'),environment)
        binary=dict(path=old['program'],sha256=old['program_sha256']);checked(binary)
        command=old['args'][:];command[command.index('--params-file')+1]=str(parameter_path)
        rows.append(dict(name=name,old_identity=old,old_parameters=record['parameters'],rollback_command=old['args'],
            rollback_environment=old_env,candidate_binary=binary,candidate_parameters=reference(parameter_path),
            candidate_environment=env_ref,candidate_command=command))
        selected=[p for p in record['loaded_libraries']if Path(p).name=='libcan_bus_transport.so']
        if len(selected)!=1:raise ValueError('Exact current transport library required')
        transports[name]=reference(selected[0]);libraries.update(record['loaded_libraries'])
    for name,digest in libraries.items():checked(dict(path=name,sha256=digest))
    c_reference=put(output/'C-REFERENCE.json',dict(plan=selected_C_plan,anchor=profile['anchor'],
        C80=calibration['snapshot']['8088']['state']['position'],fresh=fresh,
        scope='Predicted startup absolute value from current driver snapshot; fresh raw RID80 must corroborate within2BIN',
        current_RID80_measurement_claimed=False,post_restart_anchor_tolerance=2*25/65535,hardware_admission=False))
    plan_ref=put(transition/'PLAN.json',dict(prepared=True,no_enable=True,rows=rows,current_binding=current_binding,
        calibration=fresh,no_rebase=True,total_deadline_s=180,prior_qualified_restore=current['raw_audit'],
        C_plan=selected_C_plan,C_reference=c_reference,task_plan=task_plan,execution_contract=execution_contract,
        prior_plan_origin_reuse_admitted=False,scope='One disabled '+purpose+' using immutable unloaded task data'))
    previous=transition/'previous-DEPLOYMENT.json'
    with previous.open('xb')as stream:stream.write(checked(current['manifest']))
    static=('candidate_gap','short_source_build','native_mode4_candidate','scheduler_launcher','named_driver_build','pilot_build','pilot_C_source')
    bindings={k:template[k]for k in static}
    for item in bindings.values():checked(item)
    bindings.update(plan=plan_ref,lifecycle_config=config_ref,current_wrapper=current_wrapper,
        current_manifest=current['manifest'],previous_manifest=reference(previous),core=current['core'],
        core_environments=current['core_environments'],old_epoch=current['epoch'],
        legacy_source='bilateral_b38c17e24969a0fc',bandwidth={'1':100.,'2':100.,'3':40.},
        helper_environment=environment_ref,no_enable=True,automatic_original_recovery_max=1,
        approved_runtime_libraries=libraries,expected_candidate_transport=transports,calibration=fresh)
    tools=Path(__file__).parent
    entries=[r['path']for r in bundle['files']]+[current_wrapper['path']]+[str(supervisor/n)for n in
        ('free_lower_disabled_recovery.py','free_lower_startup_geometry.py','disabled_geometry_binding.py')]
    pins=local_import_closure(entries,[supervisor,lifecycle,tools,workspace,workspace.parent])
    pins += [profile_ref,task_plan,execution_contract,lifecycle_bundle,config['runtime_build'],current_binding,
             reference(workspace/'session1385-disabled-validation-and-K20-eligibility001/PHYSICAL-DISABLED-STOP-COMPONENT001.json'),
             reference(workspace/'session1574ab-K20-positive-lowlocal001/RECOVERY-AVAILABILITY-QUALIFICATION001.json')]
    if any(Path(p['path']).name=='INITIAL.json'for p in pins):raise ValueError('Unexpected mutable metadata dependency')
    bindings['source_pins']=list({p['path']:p for p in pins}.values())
    bindings_ref=put(transition/'BINDINGS.json',bindings)
    return dict(configuration=config_ref,plan=plan_ref,bindings=bindings_ref,environment=environment_ref,
        transition_source=reference(lifecycle/(purpose+'_transition.py')),
        finalizer_source=reference(lifecycle/(purpose+'_finalize.py')),
        output=str(output),qualification_pending=True,hardware_execution_started=False)
