"""Normalize current observations and run the existing complete-entry checks.

Normalization is file-only. Validation performs the original read-only process
and core checks, never a controller start, enable or parent execute operation.
"""
import importlib.util
from pathlib import Path
import sys

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read,checked


def current_inputs(task_ref):
    c=read(task_ref);p=read(c['runtime_profile']);core=read(c['current_binding'])
    entry=read(c['entry_reference']);result=read(entry['result'])
    if (entry['runtime_profile']!=c['runtime_profile']or entry['current_binding']!=c['current_binding']
            or result['passed']is not True):raise ValueError('Actual entry/core/profile differs')
    if any(core.get(k)is not True for k in ('completed','no_enable_requested','native_reference_restored','B_reference_preserved')):
        raise ValueError('Disabled core deployment incomplete')
    checked(core['raw_audit']);checked(core['C_plan'])
    if (core['C_plan']['sha256']!=p['plan']['sha256']
            or Path(core['C_plan']['path']).read_bytes()!=Path(p['plan']['path']).read_bytes()):
        raise ValueError('Core source plan differs from current profile')
    broker=read(core['broker_parameter_snapshot'])
    if (broker['read_only']is not True or broker['epoch']!=core['epoch']
            or any(broker['identity'][k]!=core['broker_record']['identity'][k]for k in('pid','start_ticks'))
            or broker['actual_parameters']['fixed_c_endpoint_plan_sha256']!=p['plan']['sha256']):
        raise ValueError('Actual broker readback/core/plan differs')
    return c,p,core,entry,result,broker


def normalize_active(task_ref):
    c,p,core,entry,result,broker=current_inputs(task_ref)
    if c['role']!='active':raise ValueError('Active observations required')
    root=Path(c['task_directory']);output=Path(c['output_directory'])
    idle=read(reference(root/'IDLE-RESULT003.json'));snapshot=read(reference(root/'LAUNCH-SNAPSHOT.json'))
    processes=read(reference(root/'ACTUAL-PROCESSES.json'));pins=read(c['launch_pins'])
    if (idle['passed']is not True or idle['no_enable']is not True or idle['no_start']is not True
            or Path(idle['output'])!=output or snapshot['bus']['epoch']!=core['epoch']
            or snapshot['native_reference']!=entry['result']):raise ValueError('Actual IDLE observation differs')
    records={'broker':core['broker_record']['identity']}
    records.update({name:next(row['identity']for row in core['selected_driver_records']if '__ns:=/motor_'+str(a)in row['identity']['args'])for a,name in enumerate('ABC',1)})
    if any(processes[role][k]!=identity[k]for role,identity in records.items()for k in('pid','start_ticks')):
        raise ValueError('IDLE inspected another actual core')
    pin_validation=read(reference(root/'PIN-VALIDATION001.json'))
    if (pin_validation['passed']is not True or pin_validation['current_binding']!=c['current_binding']
            or pin_validation['pins']!=c['launch_pins']):raise ValueError('IDLE pin validation differs')
    bp=put(root/'BROKER-ACTUAL-PARAMETERS.json',broker['actual_parameters'])
    deployment=put(root/'NORMALIZED-DEPLOYMENT-RECEIPT.json',dict(completed=True,no_enable_requested=True,
        native_reference_restored=True,B_reference_preserved=True,
        core_processes={k:processes[k]for k in('broker','A','B','C')},recovery_binding=pins['recovery'],
        epoch=core['epoch'],broker_parameter_snapshot=bp,actual_deployment=c['current_binding'],
        independent_raw_audit=core['raw_audit'],actual_broker_readback=core['broker_parameter_snapshot'],
        current_reference=entry['result']))
    graph_refs=[task_ref,c['owner_bundle'],c['entry_reference'],core['raw_audit'],
        core['broker_parameter_snapshot']]+[reference(root/name)for name in
        ('controller003.yaml','ACTUAL-GRAPH.json','PIN-VALIDATION001.json','IDLE-RESULT003.json')]
    graph_refs += [row['parameters']for row in [core['broker_record'],*core['selected_driver_records']]]
    for ref in graph_refs:checked(ref)
    return dict(parameter_snapshot=reference(output/'IDLE-PARAMETERS.json'),snapshot=reference(root/'LAUNCH-SNAPSHOT.json'),
        processes=reference(root/'ACTUAL-PROCESSES.json'),deployment_receipt=deployment,broker_parameters=bp,
        graph_refs=graph_refs,native_entry=result['summary']['native_entry'])


def normalize_passive(task_ref):
    c,p,core,entry,result,broker=current_inputs(task_ref)
    if c['role']!='passive':raise ValueError('Passive observations required')
    after=read(result['after']);status=result['statuses'][-1]['value']
    if status['epoch']!=core['epoch']or dict(zip(status['client_names'],status['client_tokens']))!=core['tokens']:
        raise ValueError('Independent entry bus identity differs')
    states={str(a):after['snapshot'][port]['state']for a,port in [(1,'8081'),(2,'8082'),(3,'8088')]}
    # Passive origins have always come from z.fresh MotorState.position.
    # Preserve this provenance; do not manufacture a MotorFeedback capture.
    snapshot=put(Path(c['task_directory'])/'BOUND-SNAPSHOT.json',dict(states=states,bus=status,
        controllers=dict(legacy=after['snapshot']['8084']['state']),source=result['after'],
        bus_source=entry['result'],scope='Disabled MotorState origins and paired-reader actual bus status; no MotorFeedback observation claimed'))
    return dict(snapshot_ref=snapshot,native_entry=result['summary']['native_entry'],
        origin_positions={a:state['position']for a,state in states.items()})


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);value=importlib.util.module_from_spec(spec)
    sys.modules[name]=value;spec.loader.exec_module(value);return value


def validate(task_ref):
    import unloaded_task_context as context
    from check_unloaded_standalone_entry import check as standalone_check
    if context.reference()!=task_ref:raise ValueError('Validation task/environment differs')
    context.prepare_imports();c=context.configuration();root=Path(c['task_directory']);sup=Path(c['supervisor'])
    # Importing a nested executable in this interpreter can mask its missing
    # path bootstrap. Exercise its real CLI in a fresh process before sealing.
    environment=reference(root/'environment.json')
    standalone=standalone_check(Path(c['runtime_build']['path']).parent,
        environment if c['role']=='active'else None,
        environment if c['role']=='passive'else None,root/'standalone-entry-checks')
    if standalone['passed']is not True:raise ValueError('Actual standalone entrypoint check failed')
    z=context.current_wrapper();initial=context.entry_snapshot(z,'preparation')
    parent_ref=reference(root/'PARENT-CONFIG.json')
    if c['role']=='active':
        parent=module('unloaded_actual_parent_check',sup/'parent_runner.DRAFT.py')
        monitor=module('unloaded_actual_monitor_check',sup/'monitor/stop_monitor.DRAFT.py')
        recorder=module('unloaded_actual_recorder_check',sup.parent/'recorder/ab_qualified_recorder.py')
        config,mc,digest=parent.load_config(Path(parent_ref['path']))
        monitor.validate_config(mc);monitor.validate_binding(mc,read(mc['binding_receipt']))
        from physical_execution_scope import validate_physical_launch
        validate_physical_launch(mc,'monitor')
        recorder.physical_recording_binding(parent_ref['path'],digest,config['controller_fqn'],config['controller_source'],config['c_source'])
        checks=['parent_complete_entry','monitor_complete_entry','recorder_complete_entry']
    else:
        from passive_reference_monitor import load_config
        load_config(Path(parent_ref['path']))
        checks=['passive_parent_monitor_complete_entry']
    fresh_ref=put(root/'FINAL-PREPARATION-FRESH.json',initial)
    return put(root/'FINAL-ENTRY-VALIDATION.json',dict(passed=True,parent_config=parent_ref,
        task_configuration=task_ref,actual_fresh=fresh_ref,checks=checks,software_fixture=not c['hardware_admission'],
        standalone_entrypoints=reference(root/'standalone-entry-checks/RESULT.json'),
        hardware_execution_started=False,no_ROS_initialization=True,no_parent_execute=True))
