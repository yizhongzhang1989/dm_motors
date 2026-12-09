"""One STOP and exact IDLE retirement before a trial parent has been started.

Uses the original raw disabled STOP observer. There is no enable, target,
controller start or core restart capability. A phase expiry never prevents
this cleanup; an exclusive abort marker prevents later trial admission.
"""
import json
import os
from pathlib import Path
import signal
import time
import traceback

import unloaded_task_context as context
from unloaded_runtime_context import read


def exited(identity):
    try:fields=Path('/proc',str(identity['pid']),'stat').read_text().rsplit(') ',1)[1].split()
    except (FileNotFoundError,ProcessLookupError):return True
    return fields[19]!=identity['start_ticks']or fields[0]in('Z','X')


def preparation_owners(c):
    d=Path(c['task_directory']);refs=[]
    for name in ('PARENT-SPAWN.json','PHYSICAL-INTENT.json','ROOT-TRIAL-RESULT.json'):
        if (d/name).exists():raise ValueError('Trial parent/intent/result exists; use its actual terminal path')
    for stage,program_name in [('IDLE','launch_idle.py'),('TRIAL','run_'+c['role']+'.py')]:
        guard=d/(stage+'-GUARD-INTENT.json');intent=d/(stage+'-OWNER-INTENT.json')
        if not guard.exists()and not intent.exists():continue
        ref=context.file_reference(d/(stage+'-OWNER-RUN.json'));owner=read(ref)
        program=context.file_reference(Path(c['owner_bundle']['path']).parent/program_name)
        if (owner.get('task_configuration')!=context.reference()or owner.get('program')!=program
                or owner.get('environment')!=context.file_reference(d/'environment.json')
                or owner.get('child_exit_confirmed')is not True or not owner['child_identity'].get('start_ticks')
                or not exited(owner['child_identity'])):
            raise ValueError('Preparation launcher is not exactly closed')
        refs.append(ref)
    return refs


def admit():
    c=context.configuration()
    if c['hardware_admission']is not True or c['phase'].get('hardware_admission')is not True:
        raise ValueError('Software preparation abort cannot access the physical rig')
    refs=preparation_owners(c)
    with (Path(c['task_directory'])/'ABORT-GUARD-INTENT.json').open('x')as stream:
        json.dump(dict(at=time.monotonic(),task_configuration=context.reference(),preparation_owners=refs,
            maximum_calls=1,cleanup_only=True,no_phase_extension=True),stream)
    return refs


def research_controllers():
    result=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:args=p.joinpath('cmdline').read_bytes().split(b'\0')
        except OSError:continue
        if b'__ns:=/research_session275_c60'in args:result.append(int(p.name))
    return result


def run():
    context.prepare_imports();owners=admit();c=context.configuration();d=Path(c['task_directory'])
    z=context.current_wrapper();m=z.m
    # This baseline was independently read while disabled before IDLE. STOP
    # must also work if the current bus is already fault-latched, so do not
    # require the fresh wrapper's ready-state predicate before requesting it.
    initial=read(c['entry_result']['after'])
    from free_lower_disabled_recovery import terminal_reference
    from root_disabled_stop import observe_stop,drain_frames
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from can_bus.msg import Frame
    from std_srvs.srv import Trigger
    rclpy.init();node=rclpy.create_node('unloaded_preparation_outer_stop',enable_rosout=False,start_parameter_services=False)
    latest={};problem=None;stop_passed=False;retired=None
    def raw(v):
        data=bytes(v.data)
        if v.can_id==0 and len(data)==8 and data[0]in(1,2,3)and not(data[1]==0 and data[2]in(51,85,170)):
            latest[data[0]]=dict(kind='RX',id=v.can_id,length=v.length,channel=v.channel,fd=v.fd,brs=v.brs,
                extended=v.extended,rtr=v.rtr,error=v.error,data=data.hex(),ns=v.received_steady)
    sub=node.create_subscription(Frame,'/can/main/rx',raw,QoSProfile(depth=8192,reliability=ReliabilityPolicy.BEST_EFFORT))
    stop=node.create_client(Trigger,'/can/main/emergency_stop')
    def pump():rclpy.spin_once(node,timeout_sec=.0002)
    try:
        deadline=time.monotonic()+5
        while not(stop.service_is_ready()and len(latest)==3):
            if time.monotonic()>=deadline:raise RuntimeError('Preparation STOP discovery exceeded5s')
            pump()
        proof=observe_stop(request=lambda:stop.call_async(Trigger.Request()),pump=pump,
            drain=lambda:drain_frames(sub,raw),
            verify=lambda now,sent:terminal_reference(initial['snapshot'],latest,now,sent),latest=latest)
        m.write(d/'PREPARATION-OUTER-STOP.json',dict(passed=True,**proof));stop_passed=True
    except BaseException:
        problem=traceback.format_exc()
        m.write(d/'PREPARATION-OUTER-STOP.json',dict(passed=False,error=problem,latest=latest))
    finally:
        try:
            spawned=d/'CONTROLLER-SPAWN003.json'
            if spawned.exists():
                if c['role']!='active':raise ValueError('Passive preparation unexpectedly owns a controller')
                identity=read(context.file_reference(spawned))['identity']
                if not exited(identity):
                    m.identity(identity);os.kill(identity['pid'],signal.SIGINT);deadline=time.monotonic()+5
                    while not exited(identity)and time.monotonic()<deadline:pump()
                if not exited(identity):raise RuntimeError('Exact owned IDLE controller did not retire')
                retired=dict(identity=identity,exited=True,at=time.monotonic())
            else:retired=dict(identity=None,exited=True,no_owned_controller_spawn=True,at=time.monotonic())
            remaining=research_controllers()
            if remaining:raise ValueError('Research controller still present: '+str(remaining))
            m.write(d/'PREPARATION-CONTROLLER-RETIRED.json',retired)
        except BaseException:problem=(problem or '')+traceback.format_exc()
        node.destroy_node();rclpy.shutdown()
        result=dict(passed=stop_passed and problem is None,at=time.monotonic(),problem=problem,
            preparation_aborted=True,task_configuration=context.reference(),runtime_profile=c['runtime_profile'],
            current_binding=c['current_binding'],preparation_owners=owners,
            outer_stop=context.file_reference(d/'PREPARATION-OUTER-STOP.json'),
            controller_retired=context.file_reference(d/'PREPARATION-CONTROLLER-RETIRED.json')if retired is not None and (d/'PREPARATION-CONTROLLER-RETIRED.json').exists()else None,
            no_parent_intent=True,no_parent_spawn=True,no_new_motion=True,phase_not_extended=True)
        m.write(d/'PREPARATION-ABORT-RESULT.json',result)
    print(json.dumps(result),flush=True)
    return 0 if result['passed']else 1


if __name__=='__main__':raise SystemExit(run())
