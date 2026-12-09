#!/usr/bin/env python3
"""Preview, or atomically apply stopped-only settings to the dedicated surface research node."""
import argparse
import json
import sys
import time
from gains import parameters

FQN = '/research_ordinary_k20_001/bilateral_control'
PROFILE = 'surface_tunable_v1'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stiffness',type=float,required=True,help='Nm/rad, 20..1000')
    parser.add_argument('--local-damping',type=float,required=True,help='Nm s/rad, 0.25..1.5')
    parser.add_argument('--coupling-damping',type=float,required=True,help='Nm s/rad, 0..0.35')
    parser.add_argument('--apply-stopped',action='store_true',help='Apply one transaction after fresh IDLE checks; never starts motors')
    parser.add_argument('--controller-source',help='Exact expected instance source from the current IDLE record')
    args=parser.parse_args()
    try:cfg=parameters(args.stiffness,args.local_damping,args.coupling_damping)
    except ValueError as ex:parser.error(str(ex))
    if args.apply_stopped and not args.controller_source:parser.error('Applying requires --controller-source')
    if not args.apply_stopped:
        print(json.dumps(dict(profile=PROFILE,node=FQN,parameters=cfg,native_D=2*cfg['coupling_damping']+cfg['local_damping'],
                              mode='preview',note='Selectable range is not a hardware validation of every damping combination.'),indent=2))
        return 0
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter, parameter_value_to_python
    from rcl_interfaces.srv import GetParameters, SetParametersAtomically
    from dm_motor_interfaces.msg import BilateralState, MotorState
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    rclpy.init();node=Node('surface_apply_stopped',enable_rosout=False,start_parameter_services=False)
    latest={}; qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    def remember(k):return lambda msg:latest.update({k:(time.monotonic(),msg)})
    def ready():
        now=time.monotonic()
        if 'ab' not in latest or any(i not in latest for i in (1,2,3)):return False
        for key,(when,msg) in latest.items():
            if now-when>.1 or msg.phase!=0:return False
            if key=='ab':
                if not (msg.controller_source==args.controller_source and msg.stop_confirmed and PROFILE in msg.message):return False
            elif (msg.status!=0 or not msg.ready or not msg.feedback_fresh or not msg.absolute_position_valid or
                  msg.host_fault or msg.device_fault or msg.active_source or msg.control_owner or msg.task_active or msg.target_active or
                  not 0<=now-msg.feedback_receive_time<.02):return False
        return True
    def wait(pred,timeout=4.):
        end=time.monotonic()+timeout
        while not pred() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
        if not pred():raise RuntimeError('No fresh expected IDLE instance/response before deadline')
    try:
        subs=[node.create_subscription(BilateralState,FQN+'/state',remember('ab'),qos)]
        subs.extend(node.create_subscription(MotorState,f'/motor_{i}/state',remember(i),qos)for i in(1,2,3))
        read=node.create_client(GetParameters,FQN+'/get_parameters')
        service=node.create_client(SetParametersAtomically,FQN+'/set_parameters_atomically')
        wait(lambda:read.service_is_ready() and service.service_is_ready() and ready())
        keys=['research_profile',*cfg]
        def obtain():
            future=read.call_async(GetParameters.Request(names=keys));wait(future.done)
            return dict(zip(keys,[parameter_value_to_python(p) for p in future.result().values]))
        previous=obtain()
        if previous.get('research_profile')!=PROFILE:raise RuntimeError('Expected surface research profile not present')
        wait(ready)
        # One request only. A timeout does not imply rejection, so do not resend.
        future=service.call_async(SetParametersAtomically.Request(parameters=[Parameter(k,value=v).to_parameter_msg()for k,v in cfg.items()]))
        wait(future.done);answer=future.result().result
        if not answer.successful:raise RuntimeError('Settings rejected: '+answer.reason)
        actual=obtain()
        if actual!={'research_profile':PROFILE,**cfg}:raise RuntimeError('Readback mismatch')
        wait(ready);print(json.dumps(dict(node=FQN,source=args.controller_source,before=previous,actual=actual,start_requested=False),indent=2))
    finally:node.destroy_node();rclpy.shutdown()
    return 0

if __name__=='__main__':
    sys.exit(main())
