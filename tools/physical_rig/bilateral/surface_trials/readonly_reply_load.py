"""Finite read-only cached-operation polling while every motor is disabled.

No register submissions, targets, leases, enable/disable, or parameter writes.
Operation-result polling reads the driver's cached completed record only.
"""
import argparse
import gzip
import json
import os
from pathlib import Path
import time


def run(output, operation_id, expected_raw):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from can_bus.msg import Frame
    from dm_motor_interfaces.msg import MotorRequest, MotorReply, MotorFeedback, MotorState, MotorSetpoint
    assert 0<operation_id<2**32 and 0<=expected_raw<2**32
    output=Path(output);output.mkdir()
    trace=gzip.open(output/'trace.jsonl.gz','xt',compresslevel=1)
    rclpy.init();node=Node('readonly_reply_load_'+str(os.getpid()),start_parameter_services=False,enable_rosout=False)
    source='readonly_cached_operation_'+str(os.getpid())
    q=lambda reliable:QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
    pub=node.create_publisher(MotorRequest,'/motor_1/control',q(True))
    subscriptions=[];states={};feedback={};raw={};sent={};received={};events=[];failure=None
    def emit(kind,**row):
        trace.write(json.dumps(dict(kind=kind,callback=time.monotonic(),**row),separators=(',',':'))+'\n')
    def add(typ,topic,callback,reliable=False):
        sub=node.create_subscription(typ,topic,callback,q(reliable));subscriptions.append((sub,callback))
    def on_state(a,msg):
        assert msg.ready and msg.status==0 and msg.phase==msg.DISABLED and not msg.target_active and not msg.task_active and not msg.host_fault
        states[a]=(msg.feedback_receive_time,time.monotonic())
        emit('state',axis=a,acquired=msg.feedback_receive_time,count=msg.feedback_count,cycles=msg.control_cycle_count,period_ms=msg.period_ms)
    def on_feedback(a,msg):
        assert not msg.target_active
        feedback[a]=msg.receive_time
        emit('feedback',axis=a,acquired=msg.receive_time,count=msg.feedback_count)
    def on_wire(kind,msg):
        if kind=='TX':assert msg.can_id not in(1,2,3),'Unexpected axis command while disabled'
        if kind=='RX' and msg.can_id==0 and msg.length==8 and len(msg.data)==8:
            a=msg.data[0]&15
            if a in(1,2,3) and not(msg.data[1]==0 and msg.data[2]in(51,85,170)):
                assert msg.data[0]>>4==0,'Active physical status'
                raw[a]=msg.received_steady*1e-9
                emit('RX',axis=a,acquired=raw[a])
    def on_reply(msg):
        if msg.client_id!=source:return
        assert msg.kind==5 and msg.success and msg.state==1 and msg.address==80 and msg.raw_value==expected_raw
        assert msg.request_id in sent and msg.request_id not in received
        now=time.monotonic();received[msg.request_id]=now
        source_age=(node.get_clock().now().nanoseconds-msg.header.stamp.sec*10**9-msg.header.stamp.nanosec)*1e-9
        emit('reply',sequence=msg.request_id,round_trip=now-sent[msg.request_id],source_age=source_age)
    def on_target(msg):raise AssertionError('Unexpected target during disabled read-only probe')
    for a in(1,2,3):
        add(MotorState,f'/motor_{a}/state',lambda msg,a=a:on_state(a,msg))
        add(MotorFeedback,f'/motor_{a}/feedback',lambda msg,a=a:on_feedback(a,msg))
        add(MotorSetpoint,f'/motor_{a}/target',on_target)
    add(MotorReply,'/motor_1/control_result',on_reply,True)
    add(Frame,'/can/main/rx',lambda msg:on_wire('RX',msg))
    add(Frame,'/can/main/tx_observed',lambda msg:on_wire('TX',msg))
    start=time.monotonic();cursor=0;sequence=0;next_query=None;last_phase=None;maximum_publish=0.
    try:
        while time.monotonic()-start<15.:
            empty=0
            for _ in range(128):
                sub,callback=subscriptions[cursor];cursor=(cursor+1)%len(subscriptions)
                with sub.handle:result=sub.handle.take_message(sub.msg_type,sub.raw)
                if result is None:empty+=1
                else:empty=0;callback(result[0])
                if empty==len(subscriptions):break
            now=time.monotonic();elapsed=now-start
            phase='baseline'if elapsed<3. else '100Hz'if elapsed<6. else '500Hz'if elapsed<12. else 'recovery'
            if phase!=last_phase:
                events.append(dict(phase=phase,time=now));emit('phase',phase=phase);last_phase=phase;next_query=now
            if phase in('100Hz','500Hz'):
                assert pub.get_subscription_count()>0
                assert all(a in states and a in feedback and a in raw and
                    0<=now-states[a][0]<.020 and 0<=now-states[a][1]<.020 and
                    0<=now-feedback[a]<.020 and 0<=now-raw[a]<.020 for a in(1,2,3)), 'Disabled observation exceeds20ms'
                if now>=next_query:
                    sequence+=1;assert sequence<=4000
                    request=MotorRequest(client_id=source,request_id=sequence,valid_for=.3,kind=5,operation_id=operation_id)
                    assert not request.operation and not request.write and not request.addresses and not request.token
                    request.header.stamp=node.get_clock().now().to_msg()
                    sent[sequence]=time.monotonic();pub.publish(request)
                    maximum_publish=max(maximum_publish,time.monotonic()-sent[sequence])
                    emit('query',sequence=sequence,sent=sent[sequence])
                    next_query=now+(1/100 if phase=='100Hz'else 1/500)
            if empty==len(subscriptions):time.sleep(.0001)
        assert set(sent)==set(received),'Missing query replies'
    except BaseException as e:failure=repr(e)
    finally:
        end=time.monotonic();node.destroy_node();rclpy.shutdown();trace.close()
        with(output/'RESULT.json').open('x')as f:
            json.dump(dict(readonly=True,source_id=source,operation_id=operation_id,expected_raw=expected_raw,
                started=start,finished=end,events=events,sent=len(sent),received=len(received),maximum_publish_s=maximum_publish,
                failure=failure,scope='Cached result lookup load only, not active control or native sampling qualification.'),f,indent=2);f.write('\n')
    return int(failure is not None)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--operation-id',required=True,type=int);p.add_argument('--expected-raw',required=True,type=int)
    a=p.parse_args();raise SystemExit(run(a.output,a.operation_id,a.expected_raw))
