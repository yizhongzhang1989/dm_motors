"""Finite private-domain protocol test; no hardware adapter or HTTP control."""
import json
import os
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from can_bus.msg import Frame, Status, TxCompletion
from dm_motor_interfaces.msg import MotorCommand, MotorRequest, MotorReply, MotorSetpoint, MotorState
from rosidl_runtime_py.convert import message_to_ordereddict


def run(config):
    assert os.environ.get('ROS_DOMAIN_ID') == '209' and config['virtual'] is True
    ns = config['namespace']; assert ns.startswith('/session307/')
    out = Path(config['output']); assert out.is_dir()
    rclpy.init(); node = Node('exclusive_probe', namespace=ns)
    states, replies, controls, targets, wires, state_rows, marks = {}, {}, [], [], [], [], {}
    received_frames, completions, broker_states = [], [], []
    control_pub, source_pub, brake_pub, legacy_pub, subscriptions = {}, {}, {}, {}, []
    streams = {}; sequence = 0; request_id = 0; next_send = time.monotonic()
    result = dict(passed=False, hardware_admission=False)

    def got_state(axis, msg):
        states[axis] = msg
        state_rows.append(dict(at=time.monotonic(), axis=axis, phase=msg.phase, status=msg.status,
                               owner=msg.control_owner, source=msg.active_source, remaining=msg.lease_remaining,
                               simulated=msg.simulated, target_active=msg.target_active,
                               task_active=msg.task_active, q=msg.position, v=msg.velocity,
                               feedback_count=msg.feedback_count, feedback_received=msg.feedback_receive_time))

    def got_reply(axis, msg):
        replies[axis, msg.client_id, msg.request_id, msg.kind] = dict(
            at=time.monotonic(), axis=axis, client=msg.client_id, request_id=msg.request_id,
            kind=msg.kind, success=msg.success, token=msg.token, remaining=msg.remaining,
            target_sequence=msg.target_sequence, message=msg.message)

    for axis in (1, 3):
        endpoint=f'{ns}/motor_{axis}/'
        control_pub[axis] = node.create_publisher(MotorRequest, endpoint+'control', 64)
        source_pub[axis] = node.create_publisher(MotorSetpoint, endpoint+'target', 32)
        brake_pub[axis] = node.create_publisher(MotorSetpoint, endpoint+'target', 32)
        legacy_pub[axis] = node.create_publisher(MotorCommand, endpoint+'command',
                                              QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        subscriptions.append(node.create_subscription(MotorState,endpoint+'state',lambda msg,a=axis:got_state(a,msg),32))
        subscriptions.append(node.create_subscription(MotorReply,endpoint+'control_result',lambda msg,a=axis:got_reply(a,msg),4096))
    subscriptions.append(node.create_subscription(Frame,ns+'/can/main/tx_observed',lambda msg:wires.append(
        dict(at=time.monotonic(),received=msg.received_steady*1e-9,axis=msg.can_id,data=bytes(msg.data).hex())),8192))
    subscriptions.append(node.create_subscription(Frame,ns+'/can/main/rx',lambda msg:received_frames.append(
        dict(at=time.monotonic(),received=msg.received_steady*1e-9,can_id=msg.can_id,data=bytes(msg.data).hex())),8192))
    # Keep objects during the finite protocol; serialize after both axes are off.
    subscriptions.append(node.create_subscription(TxCompletion,ns+'/can/main/tx_completed',
                                                 lambda msg:completions.append((time.monotonic(),msg)),8192))
    subscriptions.append(node.create_subscription(Status,ns+'/can/main/status',
                                                 lambda msg:broker_states.append((time.monotonic(),msg)),32))

    def spin(duration):
        nonlocal next_send, sequence
        end=time.monotonic()+duration
        while time.monotonic()<end:
            now=time.monotonic()
            if now>=next_send:
                next_send=now+.002
                for (axis,label),spec in list(streams.items()):
                    sequence+=1
                    msg=MotorSetpoint();msg.header.stamp=node.get_clock().now().to_msg()
                    msg.client_id=spec['client'];msg.token=spec['token'];msg.sequence=sequence
                    msg.request_id=1000000+sequence;msg.valid_for=spec.get('validity',.08)
                    msg.target.mode=1;msg.target.kd=spec['kd'];msg.target.torque=spec['torque']
                    (brake_pub if label=='brake' else source_pub)[axis].publish(msg)
                    targets.append(dict(at=now,axis=axis,label=label,client=msg.client_id,token=msg.token,
                                        sequence=sequence,request_id=msg.request_id,kd=msg.target.kd,torque=msg.target.torque))
                    if spec.get('legacy'):
                        old=MotorCommand();old.header.stamp=msg.header.stamp;old.kd=.1;old.torque=.11
                        legacy_pub[axis].publish(old)
            rclpy.spin_once(node,timeout_sec=.0005)

    def wait(predicate,timeout=3):
        deadline=time.monotonic()+timeout
        while not predicate():
            assert time.monotonic()<deadline, 'Private protocol observation timeout'
            spin(.002)

    def control(axis,client,kind,operation=0,token='',duration=0.,owner='',expected=True,**fields):
        nonlocal request_id
        request_id+=1;msg=MotorRequest();msg.header.stamp=node.get_clock().now().to_msg()
        msg.client_id=client;msg.request_id=request_id;msg.valid_for=.5;msg.kind=kind
        msg.operation=operation;msg.token=token;msg.duration=duration;msg.owner=owner
        if kind==14 and operation==5:
            msg.task.target.mode=1;msg.task.target.kd=fields.pop('brake_damping',.3)
            msg.task.target.torque=fields.pop('brake_torque',0.)
        if kind==7:
            task=msg.task;task.kind=3;task.target.mode=1;task.target.torque=.02
            task.duration=.2;task.ramp_time=.05;task.settling_time=.02;task.tolerance=.1
            task.max_velocity=1.;task.max_acceleration=10.
        for key,value in fields.items():setattr(msg,key,value)
        sent=time.monotonic();control_pub[axis].publish(msg)
        key=(axis,client,request_id,kind);wait(lambda:key in replies)
        response=replies[key]
        controls.append(dict(axis=axis,client=client,kind=kind,operation=operation,token=token,duration=duration,
                             owner=owner,request_id=request_id,sent=sent,expected=expected,reply=response,
                             request=message_to_ordereddict(msg)))
        assert response['success']==expected, (axis,kind,operation,response['message'])
        return response

    try:
        wait(lambda:len(states)==2 and all(s.ready and s.feedback_fresh and s.simulated and s.status==0 for s in states.values()),12)
        wait(lambda:all(control_pub[a].get_subscription_count() and source_pub[a].get_subscription_count() for a in (1,3)))
        wait(lambda:completions and broker_states)
        if config.get('exclusive_startup'):
            for axis in (1,3):
                old=config['previous_tokens'][str(axis)]
                control(axis,'legacy',2,1,expected=False)
                control(axis,'guardian',2,1,token=old['root'],expected=False)
                streams[axis,'source']=dict(client='source',token=old['writer'],torque=.06,kd=.1,legacy=True)
            spin(.1);streams.clear();marks['protected_startup_end']=time.monotonic()
            assert all(s.status==0 and s.phase==0 for s in states.values())
        else:
            # Default compatibility before either axis opts in.
            for axis in (1,3):control(axis,'legacy',2,1)
            wait(lambda:all(s.status==1 for s in states.values()))
            for axis in (1,3):streams[axis,'source']=dict(client='legacy',token='',torque=.03,kd=.1)
            spin(.1);marks['legacy_end']=time.monotonic();streams.clear()
            for axis in (1,3):control(axis,'legacy',2,2)
            wait(lambda:all(s.status==0 and s.phase==0 for s in states.values()));spin(.1)
        roots={axis:control(axis,'guardian',14,1,duration=5.)['token'] for axis in (1,3)}
        control(1,'intruder',14,1,duration=5.,expected=False)
        control(3,'guardian',14,2,token=roots[1],duration=5.,expected=False)
        for axis in (1,3):control(axis,'guardian',2,1,token=roots[axis])
        wait(lambda:all(s.status==1 for s in states.values()))
        writers={axis:control(axis,'guardian',14,4,token=roots[axis],owner='source')['token']for axis in (1,3)}
        for axis in (1,3):streams[axis,'source']=dict(client='source',token=writers[axis],torque=.06,kd=.1)
        spin(.08)
        control(1,'viewer',4)
        control(1,'guardian',14,3,token=roots[1],expected=False)
        control(1,'guardian',14,4,token=roots[1],owner='replacement',expected=False)
        # The writer has no authority over owner, maintenance, tasks or enable.
        for kind,operation,extra in [(2,1,{}),(2,10,{}),(2,3,{}),(1,1,{'owner':'foreign','duration':1.}),
                                     (3,0,{}),(7,0,{}),(8,0,{}),(6,0,{'value':250.}),
                                     (9,0,{'data':True}),(10,0,{}),(12,1,{}),
                                     (13,0,{'mos_temperature_stop':50.,'rotor_temperature_stop':50.})]:
            control(1,'source',kind,operation,token=writers[1],expected=False,**extra)
        control(1,'guardian',14,5,token=roots[1],brake_torque=.02,expected=False)
        marks['invalid_takeover']=time.monotonic();spin(.04)
        brakes={}
        for axis in (1,3):
            response=control(axis,'guardian',14,5,token=roots[axis]);brakes[axis]=response['token']
            marks['takeover_'+str(axis)]=response['at']
            streams[axis,'brake']=dict(client='guardian',token=brakes[axis],torque=0.,kd=.3)
            streams[axis,'source']['legacy']=True
        spin(.25)
        # Anonymous stale STOP bypasses capability and freshness checks.
        marks['unconditional_stop']=time.monotonic()
        for axis in (1,3):
            msg=MotorRequest();msg.kind=2;msg.operation=2;control_pub[axis].publish(msg)
        wait(lambda:all(s.status==0 and s.phase==0 for s in states.values()))
        spin(.08);streams.clear();marks['after_stop']=time.monotonic()
        for axis in (1,3):
            control(axis,'source',2,1,token=writers[axis],expected=False)
        # A finite task also revokes the delegated stream and finishes with FD.
        control(1,'guardian',2,1,token=roots[1]);wait(lambda:states[1].status==1)
        writer=control(1,'guardian',14,4,token=roots[1],owner='source')['token']
        streams[1,'source']=dict(client='source',token=writer,torque=.06,kd=.1)
        spin(.04);task=control(1,'guardian',7,token=roots[1]);marks['task_started']=task['at']
        wait(lambda:states[1].status==0 and states[1].phase==0);spin(.05);streams.clear();marks['task_finished']=time.monotonic()
        if config.get('brake_expiry'):
            for axis in (1,3):
                control(axis,'guardian',2,1,token=roots[axis]);wait(lambda a=axis:states[a].status==1)
                writer=control(axis,'guardian',14,4,token=roots[axis],owner='source')['token']
                streams[axis,'source']=dict(client='source',token=writer,torque=.06,kd=.1)
            spin(.04)
            for axis in (1,3):
                token=control(axis,'guardian',14,5,token=roots[axis])['token']
                streams[axis,'brake']=dict(client='guardian',token=token,torque=0.,kd=.3,validity=.020)
            spin(.06)
            marks['brake_source_pause']=time.monotonic()
            for axis in (1,3):del streams[axis,'brake']
            wait(lambda:all(s.status==0 and s.phase==0 for s in states.values()))
            spin(.05);streams.clear();marks['brake_source_stopped']=time.monotonic()
        # Both independent owner leases expire while writers keep publishing.
        expiries={}
        for axis in (1,3):
            control(axis,'guardian',2,1,token=roots[axis]);wait(lambda a=axis:states[a].status==1)
            writer=control(axis,'guardian',14,4,token=roots[axis],owner='source')['token']
            streams[axis,'source']=dict(client='source',token=writer,torque=.03,kd=.1)
        spin(.04)
        for axis in (1,3):
            control(axis,'guardian',14,2,token=roots[axis],duration=.12)
            expiries[str(axis)]=controls[-1]
        wait(lambda:all(s.status==0 and s.phase==0 for s in states.values()))
        spin(.05);streams.clear();marks['owner_expired']=time.monotonic()
        for axis in (1,3):
            control(axis,'guardian',14,2,token=roots[axis],duration=1.,expected=False)
            control(axis,'guardian',14,3,token=roots[axis])
            control(axis,'legacy',2,1,expected=False)
            new=control(axis,'guardian',14,1,duration=1.)['token']
            control(axis,'guardian',14,2,token=roots[axis],duration=1.,expected=False)
            control(axis,'guardian',14,3,token=new)
        spin(2.1)
        assert all(s.status==0 and s.phase==0 and s.simulated for s in states.values())
        result.update(passed=True,expiries=expiries)
    except BaseException as error:
        result['error']=repr(error)
        raise
    finally:
        streams.clear()
        for axis in (1,3):
            msg=MotorRequest();msg.kind=2;msg.operation=2;control_pub[axis].publish(msg)
        spin(.1)
        result.update(marks=marks,controls=controls,target_count=len(targets),wire_count=len(wires))
        for name,value in [('RESULT.json',result),('TARGETS.json',targets),('REPLIES.json',list(replies.values())),
                           ('WIRES.json',wires),('STATES.json',state_rows),('RX.json',received_frames),
                           ('COMPLETIONS.json',[dict(at=at,value=message_to_ordereddict(msg))for at,msg in completions]),
                           ('BROKER-STATES.json',[dict(at=at,value=message_to_ordereddict(msg))for at,msg in broker_states])]:
            with(out/name).open('x')as f:json.dump(value,f,indent=2);f.write('\n')
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    run(json.loads(Path(sys.argv[1]).read_text()))
