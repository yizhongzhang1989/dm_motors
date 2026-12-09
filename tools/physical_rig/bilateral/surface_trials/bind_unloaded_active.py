"""Generate active parent/monitor contracts from explicit current observations.

No ROS, process launch, live snapshot acquisition, or motor calls. The resulting
contracts still must pass the original live validators before any execution.
"""
import copy
import json
from pathlib import Path
from build_unloaded_runtime import reference
from prepare_unloaded_profile import put, validate_task_environment
from unloaded_runtime_context import read, checked, profile_scope

MONITOR_CONTRACT_KEYS=('schema','session','controller_source','axes','protocol','controller_fqn','legacy_witness',
    'selection_sha256','helper_source','ac_connected','c_disabled','active_duration_s','limits','ready_timeout_s',
    'arm_to_begin_timeout_s','max_total_duration_s','origin_tolerance_rad','bus_identity','native_observation',
    'c_source','c_plan','c_helper_source','native_entry','parent_ready_timeout_s','post_ready_timeout_s',
    'max_process_duration_s','recorder_finish_reserve_s','release_face','validation_scope','hardware_admission',
    'physical_launch','fixed_endpoint_startup')


def validate_identifiers(session, c_source):
    """Run before IDLE staging and before writing any binding artifacts."""
    if not isinstance(session,str) or not 16 <= len(session) <= 128:
        raise ValueError('Bound operator session must have 16..128 characters')
    if (not isinstance(c_source,str) or not 16 <= len(c_source) <= 128
            or not all(x.isascii() and (x.isalnum() or x in '_-.') for x in c_source)):
        raise ValueError('C source must have 16..128 ASCII identifier characters')


def bind(*,task,runtime,profile_ref,launch_pins_ref,templates,observations,source_environment,session,c_source):
    validate_identifiers(session,c_source)
    task,runtime=Path(task),Path(runtime)
    profile=read(profile_ref);pins=read(launch_pins_ref)
    if profile['role']!='active':raise ValueError('Active runtime profile required')
    protocol,face=profile_scope(profile)
    validate_task_environment(source_environment,profile_ref,launch_pins_ref)
    if any((task/name).exists()for name in ('PARENT-CONFIG.json','MONITOR-CONFIG.json','PHYSICAL-LAUNCH.json')):
        raise ValueError('One immutable task binding only')
    expected=read(profile['parameter_reference'])
    parameters=read(observations['parameter_snapshot'])
    output=Path(observations['parameter_snapshot']['path']).parent
    if parameters!=dict(expected,timing_trace_file=str(output/'controller-timing.csv')):
        raise ValueError('Actual IDLE parameter readback differs from selected59 values')
    if not(output/'controller-timing.csv').is_file():raise ValueError('Actual IDLE trace must exist before binding')
    snapshot=read(observations['snapshot']);processes=read(observations['processes'])
    if c_source in (snapshot['controllers']['controller']['controller_source'],
                    snapshot['controllers']['legacy']['controller_source']):
        raise ValueError('Distinct bound C producer source required')
    deployment=read(observations['deployment_receipt']);broker=read(observations['broker_parameters'])
    if (deployment['core_processes']!={k:processes[k]for k in('broker','A','B','C')}
            or deployment['recovery_binding']!=pins['recovery']
            or deployment['epoch']!=snapshot['bus']['epoch']
            or deployment['broker_parameter_snapshot']!=observations['broker_parameters']
            or broker['fixed_c_endpoint_plan_sha256']!=profile['plan']['sha256']):
        raise ValueError('Actual deployment, source plan, epoch or prepared recovery differs')
    for key in ('completed','no_enable_requested','native_reference_restored','B_reference_preserved'):
        if deployment.get(key)is not True:raise ValueError('Incomplete disabled deployment: '+key)
    for ref in observations['graph_refs']+[source_environment,profile_ref,launch_pins_ref]:checked(ref)
    launch=dict(schema=1,validation_scope='fixed_endpoint_physical_lifecycle',hardware_admission=True,
                domain=0,localhost_only=0,backend='serial',port='/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00',
                ac_connected=True,processes=processes,recovery_binding=pins['recovery'],
                deployment_receipt=observations['deployment_receipt'],broker_parameter_snapshot=observations['broker_parameters'],
                graph_refs=observations['graph_refs']+[profile_ref,launch_pins_ref,reference(runtime.parent/'BUILD.json')],
                snapshot=observations['snapshot'],parameter_snapshot=observations['parameter_snapshot'],actual_parameters=parameters)
    launch_ref=put(task/'PHYSICAL-LAUNCH.json',launch)
    parent=read(templates['parent']);monitor=read(templates['monitor'])
    supervisor=runtime/'supervisor';recorder=runtime/'recorder'
    legacy={k:snapshot['controllers']['legacy'][k]for k in ('controller_source','command_count','disturbance_id','angle_offset_id','angle_offset_target')}
    common=dict(protocol=protocol,release_face=face,
                session=session,controller_source=snapshot['controllers']['controller']['controller_source'],c_source=c_source,
                legacy_witness=legacy,helper_source=reference(supervisor/'trial_contract.py'),
                c_helper_source=reference(supervisor/'c26_contract.py'),validation_scope='fixed_endpoint_physical_lifecycle',
                hardware_admission=True,physical_launch=launch_ref)
    parent.update(common);monitor.update(common)
    for item in monitor['axes']:
        axis=str(item['identity']['motor_id']);state=snapshot['states'][axis];feedback=snapshot['feedback'][axis]
        item['identity']={k:state[k]for k in item['identity']}
        item.update(origin=feedback['position'],origin_receive_time=feedback['receive_time'],origin_feedback_count=feedback['feedback_count'])
    tokens=dict(zip(snapshot['bus']['client_names'],snapshot['bus']['client_tokens']))
    monitor.update(native_entry=observations['native_entry'],
                   bus_identity=dict(epoch=snapshot['bus']['epoch'],clients=[dict(axis=a,name=f'/motor_{a}/motor_controller',token=tokens[f'/motor_{a}/motor_controller'])for a in(1,2,3)]),
                   c_plan=profile['plan'],result_path=str(output/'monitor-result.json'))
    parent.update(controller_executable=profile['controller'],node_source=profile['node_source'],node_software=profile['node_software'],
                  model_selection=profile['model_selection'],model_audit=profile['model_audit'],
                  model_refs=[profile['model_selection'],profile['model_audit'],profile_ref],
                  runner_source=reference(supervisor/'parent_runner.DRAFT.py'),monitor_source=reference(supervisor/'monitor/stop_monitor.DRAFT.py'),
                  recorder_source=profile['recorder'],producer_executable=pins['producer'],producer_environment=source_environment,
                  expected_parameters=parameters,parameter_snapshot=observations['parameter_snapshot'],plan=profile['plan'],output_directory=str(output))
    parent['source_refs']=[profile_ref,launch_pins_ref,profile['node_software'],profile['recorder_review'],
                           reference(runtime.parent/'BUILD.json'),reference(supervisor/'physical_execution_scope.py')]+observations['graph_refs']
    selection=dict(selected=True,protocol=common['protocol'],controller_fqn=parent['controller_fqn'],controller_source=common['controller_source'],
                   c_source=c_source,plan=profile['plan'],model_selection=profile['model_selection'],runtime_profile=profile_ref,
                   maximum_calls=1,automatic_retry=False,qualification_claim=False)
    parent['selection']=put(task/'SELECTION.json',selection);monitor['selection_sha256']=parent['selection']['sha256']
    monitor['binding_receipt']=put(task/'MONITOR-BINDING.json',dict(completed=True,monitor_contract={k:monitor[k]for k in MONITOR_CONTRACT_KEYS}))
    parent['monitor_config']=put(task/'MONITOR-CONFIG.json',monitor)
    parent.pop('admission_receipt',None)
    parent['admission_receipt']=put(task/'PARENT-ADMISSION.json',dict(completed=True,execution_admitted=True,parent_contract=copy.deepcopy(parent),maximum_task_invocations=1))
    parent_ref=put(task/'PARENT-CONFIG.json',parent)
    put(task/'BINDING-INPUTS.json',dict(profile=profile_ref,launch_pins=launch_pins_ref,templates=templates,observations=observations,
                                      source_environment=source_environment,actual_live_validation_pending=True,hardware_execution_started=False))
    return dict(parent=parent_ref,monitor=parent['monitor_config'],launch=launch_ref)
