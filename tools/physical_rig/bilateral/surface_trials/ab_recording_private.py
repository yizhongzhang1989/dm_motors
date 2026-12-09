"""Exact AB recorder main and parent recording barrier in private ROS domain214.

Synthetic disabled messages, no physical driver/broker/controller process or
operation client. This checks recording/startup refusal, not mechanics or the
complete bilateral parent/monitor stop protocol.
"""
import argparse
import ast
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import struct
import sys
import time

CASES=('full','startup_gap','stale_feedback','foreign_target','expired_ack','repeated_barrier','busy_ab')
AB='bilateral_private_record104'
CS='identify_private_C_record104'
FQN='/research_ordinary_k20_001/bilateral_control'
LEGACY='bilateral_b38c17e24969a0fc'


def require(value,message):
    if not value:raise RuntimeError(message)


def ref(path):
    p=Path(path).resolve()
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def main(args):
    require(os.environ.get('ROS_DOMAIN_ID')=='214' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
            and 'LD_PRELOAD' not in os.environ,'Private domain214/localhost/no preload required')
    for line in (args.source/'SOURCE-SHA256.txt').read_text().splitlines():
        digest,name=line.split('  ',1);require(ref(args.source/name)['sha256']==digest,'Frozen source changed: '+name)
    sys.path.insert(0,str(args.source))
    spec=importlib.util.spec_from_file_location('frozen_AB_parent',args.source/'parent_runner.DRAFT.py')
    P=importlib.util.module_from_spec(spec);spec.loader.exec_module(P)
    require(P.ACTUAL_SELECTED is False,'Private fixture must use unadmitted preparation')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorSetpoint,MotorOutputPositionObservation,BilateralState
    from can_bus.msg import Frame,Status
    out=args.output;out.mkdir();data=out/'data';data.mkdir()
    rclpy.init();node=Node('ab_recording_private104',enable_rosout=False,start_parameter_services=False)
    qos=QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE)
    parent_feedback={};parent_states={};parent_subscriptions=[]
    for axis in (1,2,3):
        parent_subscriptions.append(node.create_subscription(MotorFeedback,f'/motor_{axis}/feedback',lambda msg,a=axis:parent_feedback.__setitem__(a,msg),qos))
        parent_subscriptions.append(node.create_subscription(MotorState,f'/motor_{axis}/state',lambda msg,a=axis:parent_states.__setitem__(a,msg),qos))
    tree=ast.parse((args.source/'parent_runner.DRAFT.py').read_text())
    stationary=next(n for n in ast.walk(tree)if isinstance(n,ast.FunctionDef)and n.name=='stationary_start_window')
    stationary_environment=dict(time=time,feedback=parent_feedback,states=parent_states,stable=[None,None,0])
    exec(compile(ast.Module(body=[stationary],type_ignores=[]),'<exact-parent-stationary-gate>','exec'),stationary_environment)
    pubs={}
    def pub(typ,topic):
        p=node.create_publisher(typ,topic,qos);pubs[topic]=p;return p
    states={a:pub(MotorState,f'/motor_{a}/state')for a in (1,2,3)}
    feedback={a:pub(MotorFeedback,f'/motor_{a}/feedback')for a in (1,2,3)}
    targets={a:pub(MotorSetpoint,f'/motor_{a}/'+('target'if a==3 else'setpoint'))for a in (1,2,3)}
    controllers={FQN:pub(BilateralState,FQN+'/state'),'/bilateral_control':pub(BilateralState,'/bilateral_control/state')}
    bus=pub(Status,'/can/main/status');rx=pub(Frame,'/can/main/rx');tx=pub(Frame,'/can/main/tx_observed')
    output81=pub(MotorOutputPositionObservation,'/motor_2/output_position_observation')
    positions={1:6.223236560821533,2:-334.29512971210136,3:7.959645748138428}
    recorder=None;error=None;barrier_error=None;closing_errors=[];reaped=None;ack=None;injection=None;start_would_be_allowed=False
    count=0;native_count=0;matched=None;due=time.monotonic();last=None;max_cycle=0.;freeze=None;target_sequence={a:0 for a in (1,2,3)}
    audit_events=[]
    def stamp(msg):msg.header.stamp=node.get_clock().now().to_msg();return msg
    def send_target(axis,source=None):
        target_sequence[axis]+=1
        targets[axis].publish(stamp(MotorSetpoint(client_id=source or (CS if axis==3 else AB),
            sequence=target_sequence[axis],request_id=target_sequence[axis],valid_for=.05)))
    def pump(strict=True):
        nonlocal count,native_count,matched,due,last,max_cycle,injection
        callback_deadline=time.monotonic()+.0005
        for _ in range(12):
            rclpy.spin_once(node,timeout_sec=0.)
            if time.monotonic()>=callback_deadline:break
        now=time.monotonic()
        if recorder:recorder.drain()
        if strict and recorder:require(recorder.process.poll() is None,'Recorder exited before FINISH')
        if now<due:
            time.sleep(min(.0002,due-now));return
        due+=.002
        if due<now-.010:due=now+.002
        if last is not None:max_cycle=max(max_cycle,now-last)
        last=now;count+=1
        if matched is None and all(p.get_subscription_count()>=2 for p in feedback.values()):matched=now
        for a in (1,2,3):
            acquired=freeze if a==3 and freeze is not None else now
            skip=(args.case=='startup_gap' and injection is None and a==1 and matched is not None and now-matched>=.080)
            if skip:injection=dict(type='startup_gap',time=now,axis=a,skipped_count=count)
            fb=MotorFeedback(motor_id=a,feedback_count=count,receive_time=acquired,position=positions[a],
                absolute_position=positions[a],native_position=(positions[a]+12.5)%25-12.5,
                absolute_position_valid=True,velocity=.06 if args.case=='busy_ab' and a==2 else 0.,torque=0.,mos_temperature=23,rotor_temperature=22,target_active=False)
            if not skip:feedback[a].publish(fb)
            state=MotorState(motor_id=a,master_id=0,mode=1,simulated=True,ready=True,phase=0,status=0,
                target_active=False,output_inhibited=True,feedback_fresh=True,feedback_receive_time=acquired,
                feedback_count=count,direction=1.,software_offset=0.,pmax=12.5,vmax=50.,tmax=10.,
                position=positions[a],absolute_position=positions[a],native_position=fb.native_position,
                absolute_position_valid=True,velocity=.06 if args.case=='busy_ab' and a==2 else 0.,torque=0.,mos_temperature=23,rotor_temperature=22)
            states[a].publish(stamp(state))
            pc=round((fb.native_position+12.5)*65535/25);vc=tc=2047
            raw=[a,pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,23,22]
            # Raw arrival clocks remain independent of deliberately stale typed
            # feedback. This fixture checks startup refusal, not raw/typed joins.
            rx.publish(stamp(Frame(can_id=0,received_steady=time.monotonic_ns(),length=8,data=raw)))
            tx.publish(stamp(Frame(can_id=0x7ff,received_steady=time.monotonic_ns(),length=7,data=[a,0,0xcc,0,0,0,0])))
        if count%4==0:
            native_count+=1;ns=time.monotonic_ns();v=struct.unpack('<f',struct.pack('<f',positions[2]))[0]
            msg=MotorOutputPositionObservation(state=1,valid=True,source_id=AB,motor_id=2,register_address=81,
                sensor='output_encoder',observation_id=native_count,observation_epoch=1,bus_epoch=214,
                profile='j4310_v12',direction=1.,software_offset=0.,mapping_p=12.5,mapping_v=50.,mapping_t=10.,
                output_position=v,raw_value=struct.unpack('<I',struct.pack('<f',v))[0],requested_steady=ns-3000,
                tx_steady=ns-2000,rx_steady=ns-1000,completed_steady=ns,completed_count=native_count)
            output81.publish(stamp(msg))
        if count%5==0:
            for fqn,p in controllers.items():
                p.publish(stamp(BilateralState(controller_source=AB if fqn==FQN else LEGACY,phase=0,
                    stop_confirmed=True,command_count=0 if fqn==FQN else 10637)))
            bus.publish(stamp(Status(epoch=214,ready=True,endpoint_ready=True,clients=3,
                client_names=['a','b','c'],client_tokens=['1','2','3'],client_faults=[False]*3,
                client_quiet=[True]*3,client_rx_ready=[True]*3,tx_count=count*3,rx_count=count*3)))
    def wait(predicate,deadline):
        while not predicate():
            require(time.monotonic()<deadline,'Fixed private wait deadline');pump()
        pump()
    def hold(span):
        until=time.monotonic()+span
        while time.monotonic()<until:pump()
    try:
        recorder_command=[sys.executable,'-B',str(args.source/'ab_qualified_recorder.py'),'--output',str(data),
            '--duration','12','--target-source',AB,'--target-axes','1','2','--controller-namespace',FQN,
            '--controller-source',AB,'--c-target-source',CS]
        if args.dedicated_wire:recorder_command+=['--dedicated-wire']
        recorder=P.Child(recorder_command,out,'recorder')
        wait(lambda:any(r['type']=='READY'for r in recorder.rows),time.monotonic()+6.)
        trial_boot=time.monotonic()
        names=set(node.get_node_names())
        if args.dedicated_wire:
            readers={n for n in names if n.startswith(('contact_raw_rx_','contact_raw_tx_'))}
            require(len(readers)==2 and sum(n.startswith('contact_raw_rx_')for n in readers)==1,'Dedicated raw readers missing')
            names-=readers
        require(names=={'ab_recording_private104','rig_read_only_recorder'},'Unexpected private domain participant')
        for axis in (1,2,3):send_target(axis)
        wait(lambda:all(any(r['type']==kind for r in recorder.rows)for kind in ['TARGETS_READY','C_TARGETS_READY','OUTPUT_OBSERVATIONS_READY']),time.monotonic()+1.)
        if args.case=='foreign_target':
            send_target(3,AB);injection=dict(type=args.case,time=time.monotonic());hold(.030)
        if args.case=='stale_feedback':
            freeze=time.monotonic();injection=dict(type=args.case,time=freeze);hold(.030)
        armed_sent=time.monotonic()
        if args.case=='busy_ab':injection=dict(type=args.case,time=armed_sent)
        try:
            ack=P.qualify_recording(recorder,wait)
            wait(stationary_environment['stationary_start_window'],min(armed_sent+8.,trial_boot+P.POST_READY-.45))
            if args.case=='expired_ack':
                injection=dict(type=args.case,time=time.monotonic());hold(.025)
            if args.case=='repeated_barrier':
                injection=dict(type=args.case,time=time.monotonic());P.qualify_recording(recorder,wait)
            P.validate_ack(ack,ack['request_sent'],time.monotonic())
            start_would_be_allowed=True  # No START call or operation publisher exists in this fixture.
        except (ValueError,RuntimeError) as exc:barrier_error=repr(exc)
        audit_events.append(dict(type='BARRIER_RESULT',time=time.monotonic(),error=barrier_error,
                                 start_would_be_allowed=start_would_be_allowed))
        freeze=None;tail_started=time.monotonic();hold(2.05);tail_ended=time.monotonic()
    except BaseException as exc:error=repr(exc)
    finally:
        if recorder:
            reaped=P.reap_child(recorder,'recorder',lambda strict=False:pump(False),closing_errors)
        node.destroy_node();rclpy.shutdown()
    result=dict(case=args.case,error=error,barrier_error=barrier_error,acknowledgement=ack,injection=injection,
        start_would_be_allowed=start_would_be_allowed,cycles=count,max_cycle_s=max_cycle,events=audit_events,
        child=reaped,cleanup_errors=closing_errors,source=ref(__file__),runtime_source=ref(args.source/'SOURCE-SHA256.txt'),
        parent=ref(args.source/'parent_runner.DRAFT.py'),recorder=ref(args.source/'ab_qualified_recorder.py'),
        private_domain=214,hardware_admission=False,no_operation_publisher=True,
        exact_stationary_gate=ast.dump(stationary,include_attributes=False),stationary_samples=stationary_environment['stable'][2],
        scope='Exact recorder main, parent Child/reaping/recording barrier and extracted stationary function with synthetic disabled ROS messages; same8s and postREADY3s reserve bounds at a declared prepared-stage clock. No actual parent START, monitor, motor stop, physical motion or stability qualification.')
    try:
        require(error is None,error);require(not closing_errors,'Child cleanup errors')
        saved=json.loads((data/'recorder-result.json').read_text());result['recording']=ref(data/'recorder-result.json')
        require(reaped['returncode']==0 and reaped['reaped'],'Recorder exit/reap failed')
        require(saved['success'],'Recorder lifecycle failed')
        require(saved['source_map']=={'1':AB,'2':AB,'3':CS},'AB/C mapping changed')
        require(saved['output_position_evidence']['2:'+AB]['valid_rows']>100,'B81 evidence absent')
        require(saved['counts']['wire']>1000,'Raw ROS frame record absent')
        for a in (1,2,3):
            span=saved['feedback_evidence'][str(a)]['receive_time']['steady']
            require(span['last']>=tail_ended-.020,'Disabled tail capture missing')
        if args.case=='full':
            require(start_would_be_allowed and barrier_error is None and saved['qualified'],'Normal barrier failed')
        else:
            require(not start_would_be_allowed and barrier_error is not None and injection is not None,'Fault not injected or not rejected')
            if args.case in ('startup_gap','stale_feedback','foreign_target'):
                require(saved['arm_recording_rejection']is not None and ack is None and not saved['qualified'],'Recording defect did not refuse qualification')
                reason=saved['arm_recording_rejection']['reason']
                expected={'startup_gap':'gaps','stale_feedback':'fixed200ms','foreign_target':'Unexpected target'}[args.case]
                require(expected.lower()in reason.lower(),'Unrelated rejection: '+reason)
            else:require(saved['qualified'] and ack is not None,'Fresh original recording unexpectedly failed')
            if args.case=='startup_gap':require(saved['feedback_evidence']['1']['counter']['feedback_count']['missing']==1,'Injected gap not retained exactly')
            if args.case=='busy_ab':require('Fixed private wait deadline'in barrier_error,'Moving AB passed stationary gate')
            if args.case=='expired_ack':require('expired'in barrier_error,'Wrong stale-ack failure')
            if args.case=='repeated_barrier':require('already consumed'in barrier_error,'Wrong replay failure')
        result['passed']=True
    except BaseException as exc:result.update(passed=False,audit_error=repr(exc))
    (out/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:result.get(k)for k in ['case','passed','error','audit_error','barrier_error']}),flush=True)
    return 0 if result['passed']else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--source',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--dedicated-wire',action='store_true')
    ap.add_argument('--case',choices=CASES,required=True);raise SystemExit(main(ap.parse_args()))
