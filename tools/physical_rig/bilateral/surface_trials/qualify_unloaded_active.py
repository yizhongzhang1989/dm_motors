"""Offline integration of the real unloaded configuration entry points.

Historical captures supply schema only. All process IDs are impossible on this
host. Only the /proc observation function is mocked, inside this test process;
the production parent, monitor and recorder validators run unchanged. No ROS
initialization, parent execution, core transition or motor command is called.
"""
import argparse
import copy
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from bind_unloaded_active import bind
from build_unloaded_runtime import reference
from prepare_unloaded_profile import prepare, put, task_environment, validate_task_environment
from unloaded_runtime_context import read, checked, BOUNDED_RETURN_ID, BOUNDED_PROGRAMS
import free_burden_start_reverse26 as source


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    sys.modules[name] = result
    spec.loader.exec_module(result)
    return result


def fixture(root, runtime, old_task, parameters, installation, environment, anchor,
            *, sources=None, positions=None, provenance=None):
    native_c = anchor * source.POSITION_BIN - 12.5
    positions = ({1: 6.465672016143799, 2: source.UPPER - .2, 3: native_c}
                 if positions is None else positions)
    profile_ref = prepare(output=root/'profile', role='active', task_id='software_fixture_'+root.name,
        positions=positions, native_C=native_c, parameter_reference=reference(parameters),
        installation=installation, sources=sources,
        provenance=dict(provenance or {},software_fixture=True, actual_hardware_snapshot=False))
    profile = read(profile_ref)
    evidence = put(root/'FIXTURE.json', dict(software_fixture=True, hardware_admission=False,
        scope='Schema-only saved observations, impossible PIDs; never execute this task'))
    old_pins = json.loads((old_task/'supervisor/PHYSICAL-PINS.json').read_text())
    recovery_plan = put(root/'RECOVERY-PLAN.json', dict(software_fixture=True,
        task_plan=reference(root/'profile/RESTORATION-TASK.json')))
    recovery = put(root/'RECOVERY-CHECKS.json', dict(passed=True, software_fixture=True,
        transition_source=installation['recovery_source'], tests=evidence, bindings=evidence, plan=recovery_plan))
    pins = dict(old_pins, recovery=recovery, controller=profile['controller'])
    if profile['profile_id'] in BOUNDED_PROGRAMS:
        pins['producer'] = read(profile['source_bundle'])['source_binary']
    pins_ref = put(root/'LAUNCH-PINS.json', pins)
    env = task_environment(environment, profile_ref, pins_ref)
    env_ref = put(root/'ENVIRONMENT.json', env)
    processes = json.loads((old_task/'ACTUAL-PROCESSES.json').read_text())
    processes['controller']['executable'] = profile['controller']
    processes['controller']['args'][0] = profile['controller']['path']
    pid_max = int(Path('/proc/sys/kernel/pid_max').read_text())
    for index, (role, process) in enumerate(processes.items()):
        old_pid = process['pid']
        process['pid'] = 1_000_000_000 + 1000*index
        assert process['pid'] > pid_max
        process['start_ticks'] = '1'
        process['threads'] = {str(process['pid'] if int(tid)==old_pid else process['pid']+n+1): state
                              for n, (tid,state) in enumerate(process['threads'].items())}
    proc_ref = put(root/'PROCESSES.json', processes)
    snapshot = json.loads((old_task/'LAUNCH-SNAPSHOT.json').read_text())
    for axis, position in positions.items():
        for kind in ('states', 'feedback'):
            snapshot[kind][str(axis)].update(position=position, absolute_position=position)
        if axis==3:
            for kind in ('states', 'feedback'):
                snapshot[kind][str(axis)]['native_position'] = native_c
    snapshot['software_fixture'] = True
    snapshot_ref = put(root/'SNAPSHOT.json', snapshot)
    broker = json.loads((old_task/'BROKER-ACTUAL-PARAMETERS.json').read_text())
    broker['fixed_c_endpoint_plan_sha256'] = profile['plan']['sha256']
    broker_ref = put(root/'BROKER-PARAMETERS.json', broker)
    deployment = dict(completed=True, no_enable_requested=True, native_reference_restored=True,
        B_reference_preserved=True, core_processes={k:processes[k]for k in('broker','A','B','C')},
        recovery_binding=recovery, epoch=snapshot['bus']['epoch'], broker_parameter_snapshot=broker_ref,
        software_fixture=True)
    deployment_ref = put(root/'DEPLOYMENT.json', deployment)
    output = root/'capture';output.mkdir()
    (output/'controller-timing.csv').touch()
    parameters_ref = put(output/'PARAMETERS.json', dict(read(profile['parameter_reference']),
        timing_trace_file=str(output/'controller-timing.csv')))
    observations = dict(parameter_snapshot=parameters_ref, snapshot=snapshot_ref, processes=proc_ref,
        deployment_receipt=deployment_ref, broker_parameters=broker_ref, graph_refs=[evidence],
        native_entry={str(a):dict(position=snapshot['states'][str(a)]['native_position'],
                                 tolerance=source.POSITION_BIN)for a in(1,3)})
    bindings = bind(task=root, runtime=runtime, profile_ref=profile_ref, launch_pins_ref=pins_ref,
        templates={k:reference(old_task/(n+'-CONFIG.json'))for k,n in [('parent','PARENT'),('monitor','MONITOR')]},
        observations=observations, source_environment=env_ref, session='offline_unloaded_'+root.name,
        c_source='offline_unloaded_source_'+root.name)
    return dict(bindings=bindings, profile=profile_ref, launch_pins=pins_ref, environment=env_ref,
                observations=observations, root=str(root), runtime=str(runtime))


def check_fixture(spec):
    runtime = Path(spec['runtime']);supervisor = runtime/'supervisor'
    sys.path.insert(0,str(supervisor))
    import physical_execution_scope as scope
    import unloaded_runtime_context as context
    parent = module('fixture_parent',supervisor/'parent_runner.DRAFT.py')
    monitor = module('fixture_monitor',supervisor/'monitor/stop_monitor.DRAFT.py')
    recorder = module('fixture_recorder',runtime/'recorder/ab_qualified_recorder.py')
    pins = context.launch_pins();root=Path(spec['root']);checks=[];seen=[]
    def rejected(name, call, message=None):
        try:
            call()
        except (ValueError, FileNotFoundError) as error:
            if message and message not in str(error):raise
            checks.append(dict(name=name, rejected=True, reason=str(error)))
        else:
            raise AssertionError('Invalid fixture was accepted: '+name)
    processes=read(spec['observations']['processes'])
    wrong_env=read(spec['environment']);wrong_env['DM_UNLOADED_PROFILE_SHA256']='0'*64
    wrong_env_ref=put(root/'WRONG-ENVIRONMENT.json',wrong_env)
    rejected('cross_profile_source_environment',lambda:validate_task_environment(
        wrong_env_ref,spec['profile'],spec['launch_pins']),'another PROFILE binding')
    for role,process in processes.items():
        rejected('real_proc_rejects_'+role,lambda r=role,p=process:scope.process_identity(
            p,r,pins[r],pins['B_preload']if r=='B'else None))
    def observation(item,role,pinned,preload=None):
        assert item==processes[role] and item['pid']>=1_000_000_000
        assert item['executable']==pinned;checked(pinned)
        scope.physical_environment(read(item['environment']),preload)
        scope.check_core_scheduling(role,item['pid'],item['threads'])
        seen.append(role)
    with patch.object(scope,'process_identity',observation):
        c,mc,digest=parent.load_config(Path(spec['bindings']['parent']['path']))
        monitor.validate_config(mc)
        monitor.validate_binding(mc,read(mc['binding_receipt']))
        scope.validate_physical_launch(mc,'monitor')
        recording=recorder.physical_recording_binding(spec['bindings']['parent']['path'],digest,
            c['controller_fqn'],c['controller_source'],c['c_source'])
        assert recording['epoch']==mc['bus_identity']['epoch']
        assert len(seen)==18 and set(seen)==scope.ROLES
        checks.append(dict(name='full_parent_monitor_recorder_entry',passed=True,observations=seen))
        bad=copy.deepcopy(mc);bad['c_plan']=spec['profile']
        rejected('monitor_wrong_plan',lambda:monitor.validate_config(bad),'Only the fixed C-only')
        bad=copy.deepcopy(mc);bad['bus_identity']['epoch']+=1
        rejected('monitor_wrong_epoch',lambda:scope.validate_physical_launch(bad,'monitor'),'route binding')
        launch=read(c['physical_launch']);launch['recovery_binding']=spec['profile']
        bad=copy.deepcopy(c);bad['physical_launch']=put(root/'WRONG-RECOVERY-LAUNCH.json',launch)
        rejected('parent_wrong_recovery',lambda:scope.validate_physical_launch(bad,'parent'),'recovery binding')
        launch=read(c['physical_launch']);launch['actual_parameters']['local_damping']+=.1
        bad=copy.deepcopy(c);bad['physical_launch']=put(root/'WRONG-PARAMETERS-LAUNCH.json',launch)
        rejected('parent_wrong_parameter_readback',lambda:scope.validate_physical_launch(bad,'parent'),
            'actual parameter snapshot differs')
        rejected('recorder_wrong_source',lambda:recorder.physical_recording_binding(
            spec['bindings']['parent']['path'],digest,c['controller_fqn'],'different_source_0000',c['c_source']),
            'Recorder and parent identities differ')
        bad=copy.deepcopy(mc);bad['limits']['torque']=1.
        rejected('monitor_relaxed_guard',lambda:monitor.validate_config(bad),'limits required')
        rejected('monitor_receipt_mismatch',lambda:monitor.validate_binding(bad,read(mc['binding_receipt'])),
            'complete monitor contract')
    # A perfectly hashed recovery from a different profile still must fail.
    task=read(read(pins['recovery'])['plan'])
    task_ref=task['task_plan'];task_value=read(task_ref)
    task_value['runtime_profile']=spec['launch_pins']
    task['task_plan']=put(root/'WRONG-RECOVERY-TASK.json',task_value)
    recovery=read(pins['recovery']);recovery['plan']=put(root/'WRONG-RECOVERY-PLAN.json',task)
    wrong=dict(pins,recovery=put(root/'WRONG-RECOVERY-CHECKS.json',recovery))
    wrong_ref=put(root/'WRONG-LAUNCH-PINS.json',wrong)
    with patch.dict(os.environ,DM_UNLOADED_LAUNCH_PINS=wrong_ref['path'],DM_UNLOADED_LAUNCH_PINS_SHA256=wrong_ref['sha256']):
        rejected('cross_profile_recovery',context.launch_pins,'another runtime profile')
    return dict(passed=True,checks=checks,hardware_admission=False,no_ros_or_motor_io=True,
        mocked_boundary='physical_execution_scope.process_identity only; impossible PIDs',
        profile=spec['profile'],bindings=spec['bindings'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spec',type=Path,required=True)
    args=parser.parse_args()
    result=check_fixture(json.loads(args.spec.read_text()))
    print(json.dumps(result,allow_nan=False))


if __name__=='__main__':main()
