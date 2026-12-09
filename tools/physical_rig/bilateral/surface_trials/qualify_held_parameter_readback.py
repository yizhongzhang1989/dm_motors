"""Read exact selected ELF parameters while IDLE in isolated ROS domain209.

No driver, broker, START service or physical controller is used. Invalid atomic
updates must leave every selected parameter unchanged.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import traceback


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('binary','parameters','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    assert os.environ['ROS_DOMAIN_ID']=='209' and os.environ['ROS_LOCALHOST_ONLY']=='1'
    args.output.mkdir()
    import rclpy
    from rclpy.parameter import parameter_value_to_python
    from rcl_interfaces.msg import Parameter,ParameterValue,ParameterType
    from rcl_interfaces.srv import GetParameters,SetParametersAtomically
    from dm_motor_interfaces.msg import BilateralState,MotorRequest,MotorSetpoint,MotorState
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    import yaml
    selected=json.loads(args.parameters.read_text());assert len(selected)==59
    assert (selected['stiffness'],selected['coupling_damping'],selected['spring_high_frequency_ratio'],
            selected['spring_transition_time'])==(200.,.35,.225,.5)
    assert selected['local_damping'] in (.8,1.5)
    namespace='/held_k200_validation_'+str(os.getpid());fqn=namespace+'/controller'
    parameter_file=args.output/'parameters.yaml'
    parameter_file.write_text(yaml.safe_dump({fqn:{'ros__parameters':selected}},sort_keys=False))
    rclpy.init();node=rclpy.create_node('held_parameter_observer',namespace=namespace,enable_rosout=False,start_parameter_services=False)
    states=[];requests=[];targets=[]
    subscriptions=[node.create_subscription(BilateralState,fqn+'/state',lambda msg:states.append(msg),10)]
    state_publishers=[]
    target_qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT)
    for axis in (selected['motor_a'],selected['motor_b']):
        subscriptions.append(node.create_subscription(MotorRequest,axis+'/control',lambda msg:requests.append(msg),10))
        subscriptions.append(node.create_subscription(MotorSetpoint,axis+'/setpoint',lambda msg:targets.append(msg),target_qos))
        state_publishers.append(node.create_publisher(MotorState,axis+'/state',1))
    def publish_disabled():
        for publisher in state_publishers:
            state=MotorState();state.header.stamp=node.get_clock().now().to_msg()
            state.phase=MotorState.DISABLED;state.status=0;state.simulated=True
            state.feedback_fresh=True;state.feedback_age=0.;state.feedback_receive_time=time.monotonic()
            publisher.publish(state)
    state_timer=node.create_timer(.002,publish_disabled)
    get=node.create_client(GetParameters,fqn+'/get_parameters')
    atomic=node.create_client(SetParametersAtomically,fqn+'/set_parameters_atomically')
    command=[str(args.binary),'--ros-args','-r','__node:=controller','-r','__ns:='+namespace,'--params-file',str(parameter_file)]
    child=subprocess.Popen(command,stdout=(args.output/'controller.log').open('xb'),stderr=subprocess.STDOUT)
    identity=dict(pid=child.pid,start_ticks=Path('/proc',str(child.pid),'stat').read_text().rsplit(') ',1)[1].split()[19])
    checks=[];failure=None
    def wait(predicate,seconds=8.):
        deadline=time.monotonic()+seconds
        while not predicate():
            if child.poll() is not None:raise RuntimeError('Selected controller exited before parameter validation')
            if time.monotonic()>=deadline:raise RuntimeError('Private parameter observation deadline')
            rclpy.spin_once(node,timeout_sec=.01)
    def call(client,request):
        future=client.call_async(request);wait(future.done);return future.result()
    def values():
        request=GetParameters.Request();request.names=list(selected)
        return dict(zip(selected,(parameter_value_to_python(v) for v in call(get,request).values)))
    try:
        wait(lambda:get.service_is_ready() and atomic.service_is_ready() and bool(states)
             and all(p.get_subscription_count() for p in state_publishers))
        deadline=time.monotonic()+.1
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.002)
        actual=values();assert actual==selected,(actual,selected)
        checks.append(dict(name='all59_exact_initial_readback',passed=True,actual=actual))
        selected_update={key:selected[key]for key in ('stiffness','local_damping','coupling_damping',
                                                      'spring_high_frequency_ratio','spring_transition_time')}
        for update,accepted in [(selected_update,True),
                                ({'spring_high_frequency_ratio':.175},False),({'stiffness':1000.},False)]:
            request=SetParametersAtomically.Request()
            request.parameters=[Parameter(name=k,value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=v)) for k,v in update.items()]
            result=call(atomic,request).result
            assert result.successful is accepted,(update,result.reason)
            assert values()==selected
            checks.append(dict(name='atomic_selected_update',request=update,accepted=result.successful,reason=result.reason,full_readback_unchanged=True))
        deadline=time.monotonic()+.2
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
        assert states and all(s.phase==BilateralState.IDLE for s in states)
        assert not targets and all(r.kind==MotorRequest.CAPABILITIES for r in requests)
        checks.append(dict(name='IDLE_only_readonly_capabilities_no_targets',passed=True,states=len(states),requests=len(requests),targets=len(targets)))
    except BaseException:failure=traceback.format_exc()
    finally:
        child.send_signal(signal.SIGINT) if child.poll() is None else None
        try:child.wait(timeout=5)
        except subprocess.TimeoutExpired:child.terminate();child.wait(timeout=3)
        node.destroy_node();rclpy.shutdown()
    stat=Path('/proc',str(identity['pid']),'stat')
    exited=not stat.exists() or stat.read_text().rsplit(') ',1)[1].split()[19]!=identity['start_ticks']
    ref=lambda p:dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
    result=dict(passed=failure is None and exited,failure=failure,checks=checks,binary=ref(args.binary),parameters=ref(args.parameters),
                source=ref(Path(__file__)),command=command,identity=identity,returncode=child.returncode,exited=exited,domain=209,
                no_START_called=True,synthetic_disabled_state=True,target_subscription_best_effort=True,
                physical_controller_starts=0,hardware_admission=False)
    (args.output/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],checks=len(checks),failure=failure,exited=exited)))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
