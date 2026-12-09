"""Finite private209 ramp: 500Hz logical waveform, 1kHz renewal, raw-CAN guards."""
import os,sys,time,json,hashlib,math,gc,traceback
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from can_bus.msg import Frame,Status,TxCompletion
from dm_motor_interfaces.msg import MotorRequest,MotorReply,MotorSetpoint,MotorState,MotorOutputPositionObservation
from rosidl_runtime_py.convert import message_to_ordereddict

def write(p,v):
    with Path(p).open('x')as f:json.dump(v,f,allow_nan=False)

def run(c):
    assert c['virtual']is True and c['domain']==209 and os.environ.get('ROS_DOMAIN_ID')=='209'
    ns=c['prefix'];assert ns=='/session312/c_balanced'
    O=Path(c['output'])/'probe';assert O.is_dir()
    rclpy.init();node=Node('finite_ramp_probe',namespace=ns)
    states={};raw={};replies={};wires=[];rx=[];state_rows=[];tx=[];observations=[];bus=[];targets=[];logical=[];controls=[]
    pubs={};sources={};subs=[];reqid=0;sequence=0;baseline=None;armed=False;decision=None;root=None;writer=None
    last_yield=time.monotonic_ns();last_fd={};begin=None;source_begin=None;next_pub=0;last_pub=None;logical_index=-1;code=2047;residual=0.;marks={};result={'passed':False,'hardware_admission':False}

    def got_state(axis,msg):
        at=time.monotonic_ns();states[axis]=(at,msg)
        state_rows.append((at,axis,msg))
    def got_rx(msg):
        at=time.monotonic_ns();d=list(msg.data);rx.append(dict(at=at,received=msg.received_steady,id=msg.can_id,data=d))
        if msg.can_id!=0 or len(d)!=8:return
        if d[0]in(1,3)and d[1]==0 and d[2]in(51,85,170):return
        axis=d[0]&15
        if axis not in(1,3):return
        p=d[1]*256+d[2];v=d[3]*16+(d[4]>>4)
        raw[axis]=dict(at=at,received=msg.received_steady,status=d[0]>>4,q=p*25/65535-12.5,v=v*100/4095-50+50/4095,pcode=p,vcode=v)
    def got_wire(msg):
        d=list(msg.data);wires.append(dict(at=time.monotonic_ns(),received=msg.received_steady,id=msg.can_id,data=d))
        if d==[255]*7+[253]:last_fd[msg.can_id]=msg.received_steady
    def got_reply(axis,msg):replies[(axis,msg.client_id,msg.request_id,msg.kind)]=(time.monotonic_ns(),msg)
    for axis in(1,3):
        endpoint=f'{ns}/motor_{axis}/';pubs[axis]=node.create_publisher(MotorRequest,endpoint+'control',64);sources[axis]=node.create_publisher(MotorSetpoint,endpoint+'target',32)
        subs.append(node.create_subscription(MotorState,endpoint+'state',lambda x,a=axis:got_state(a,x),32))
        subs.append(node.create_subscription(MotorReply,endpoint+'control_result',lambda x,a=axis:got_reply(a,x),4096))
    subs.append(node.create_subscription(Frame,ns+'/can/main/rx',got_rx,8192))
    subs.append(node.create_subscription(Frame,ns+'/can/main/tx_observed',got_wire,8192))
    subs.append(node.create_subscription(TxCompletion,ns+'/can/main/tx_completed',lambda x:tx.append((time.monotonic_ns(),x)),8192))
    subs.append(node.create_subscription(Status,ns+'/can/main/status',lambda x:bus.append((time.monotonic_ns(),x)),32))
    subs.append(node.create_subscription(MotorOutputPositionObservation,ns+'/motor_3/output_position_observation',lambda x:observations.append((time.monotonic_ns(),x)),QoSProfile(depth=1024,reliability=ReliabilityPolicy.BEST_EFFORT)))

    def emergency(reason):
        nonlocal decision,armed
        if decision is None:decision=dict(at=time.monotonic_ns(),reason=reason,raw={str(a):dict(v)for a,v in raw.items()})
        armed=False
        for axis in(1,3):
            msg=MotorRequest();msg.kind=2;msg.operation=2;pubs[axis].publish(msg)
    def check(now):
        if not armed:return
        assert baseline is not None
        for axis in(1,3):
            if axis not in raw or now-raw[axis]['received']>20000000:emergency('raw_feedback_age');return
            r=raw[axis];dq=(r['q']-baseline[axis]+12.5)%25-12.5
            if abs(dq)>=25/65535-1e-10:emergency('position_bin');return
            if abs(r['v'])>=100/4095-1e-10:emergency('velocity_bin');return
        if raw[1]['status']!=0:emergency('A_unexpected_enabled');return
        if states[1][1].host_fault or states[3][1].host_fault or states[1][1].device_fault or states[3][1].device_fault:emergency('driver_fault');return
        if not bus or now-bus[-1][0]>500000000 or bus[-1][1].backend!='virtual' or bus[-1][1].port or bus[-1][1].error:emergency('broker');return
        if begin is not None and last_fd.get(3,0)>=begin:
            if c['cutoff_expected']:
                if 'broker_FD_observed'not in marks:marks['broker_FD_observed']=now
                if now-marks['broker_FD_observed']>=30000000:emergency('broker_cutoff_observed')
            else:emergency('unexpected_driver_stop')
            return
        if source_begin is not None and now-source_begin>=600000000:emergency('finite_complete')
    def pump():
        nonlocal sequence,next_pub,last_pub,logical_index,code,residual,last_yield
        rclpy.spin_once(node,timeout_sec=0.);now=time.monotonic_ns();check(now)
        if armed and c.get('fault')=='source_pause' and source_begin is not None and now-source_begin>=100000000 and 'source_pause_at'not in marks:marks['source_pause_at']=now
        if armed and writer is not None and now>=next_pub and 'source_pause_at'not in marks:
            if last_pub is not None and now-last_pub>=4000000:emergency('publisher_gap');return
            index=(now-source_begin)//2000000 if source_begin is not None else -1
            if index==-1:code=2047
            if index>logical_index+1:emergency('logical_step_skipped');return
            if index!=logical_index:
                logical_index=index;desired=(2048*20/4095-10)if index<10 else c['direction']*(2052*20/4095-10);ideal=(desired+10)*4095/20
                code=math.floor(ideal+residual+.5);residual+=ideal-code
                assert abs(residual)<=.500000001 and 2043<=code<=2052
                logical.append(dict(index=index,at=now,desired=desired,ideal=ideal,code=code,residual=residual))
            sequence+=1;msg=MotorSetpoint();msg.header.stamp=node.get_clock().now().to_msg();msg.client_id='ramp-source';msg.token=writer;msg.sequence=sequence;msg.request_id=1000000+sequence;msg.valid_for=.004;msg.target.mode=1;msg.target.torque=(code+.5)*20/4095-10
            start=time.monotonic_ns();sources[3].publish(msg);finish=time.monotonic_ns()
            targets.append(dict(sequence=sequence,logical_index=logical_index,at=start,end=finish,stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec,code=code,torque=msg.target.torque,valid_for=.004))
            last_pub=start;next_pub=start+1000000
        if time.monotonic_ns()-last_yield>=500000:
            time.sleep(.00005);last_yield=time.monotonic_ns()
    def wait(predicate,seconds=3):
        end=time.monotonic()+seconds
        while not predicate():
            assert time.monotonic()<end,'finite private observation timeout'
            pump()
    def control(axis,client,kind,operation=0,token='',duration=0.,owner=''):
        nonlocal reqid
        reqid+=1;msg=MotorRequest();msg.header.stamp=node.get_clock().now().to_msg();msg.client_id=client;msg.request_id=reqid;msg.valid_for=.5;msg.kind=kind;msg.operation=operation;msg.token=token;msg.duration=duration;msg.owner=owner
        sent=time.monotonic_ns();pubs[axis].publish(msg);key=(axis,client,reqid,kind);wait(lambda:key in replies,.5)
        at,response=replies[key];controls.append(dict(sent=sent,received=at,request=message_to_ordereddict(msg),reply=message_to_ordereddict(response)))
        assert response.success,response.message
        return response.token
    def off():return len(states)==2 and len(raw)==2 and all(s[1].status==0 and s[1].phase==0 for s in states.values())and all(r['status']==0 for r in raw.values())
    try:
        wait(lambda:off()and all(s[1].ready and s[1].feedback_fresh and s[1].simulated for s in states.values()),12)
        wait(lambda:all(pubs[a].get_subscription_count()and sources[a].get_subscription_count()for a in(1,3))and tx and bus)
        write(O/'SCHEDULING-READY.json',dict(at=time.monotonic_ns(),pid=os.getpid()));wait(lambda:(O/'SCHEDULING-DONE.json').exists(),5)
        assert os.sched_getscheduler(0)==os.SCHED_RR|os.SCHED_RESET_ON_FORK
        gc.collect();gc.disable()
        deadline=time.monotonic()+.2
        while time.monotonic()<deadline:pump()
        root=control(3,'ramp-root',14,1,duration=5.);baseline={a:raw[a]['q']for a in(1,3)}
        assert all(time.monotonic_ns()-raw[a]['received']<4000000 for a in(1,3)),'Pre-enable raw feedback not fresh after all preparation'
        armed=True;begin=time.monotonic_ns();control(3,'ramp-root',2,1,token=root)
        if decision is None:
            writer=control(3,'ramp-root',14,4,token=root,owner='ramp-source');next_pub=time.monotonic_ns()
        # Renew the existing neutral code only after ENABLE handling has reset old
        # writers. Driver still rejects output until its own enabled feedback.
        # The ramp itself starts only after our independent raw/state witnesses.
        wait(lambda:decision is not None or raw[3]['status']==1 and states[3][1].status==1,.1)
        if decision is None:source_begin=time.monotonic_ns();next_pub=source_begin;write(O/'SOURCE-START.json',dict(at=source_begin))
        wait(lambda:decision is not None,1.)
        wait(lambda:time.monotonic_ns()-decision['at']>=30000000 and off() and any(v['id']==3 and v['data']==[255]*7+[253] and v['received']>=begin for v in wires),.2);marks['off_observed']=time.monotonic_ns()
        marks['tail_start']=time.monotonic_ns();end=marks['tail_start']+2100000000
        while time.monotonic_ns()<end:pump();assert off()
        marks['tail_end']=time.monotonic_ns()
        if abs(states[3][1].velocity)<=.05 and time.monotonic_ns()-raw[3]['received']<=20000000:
            control(3,'ramp-root',14,3,token=root);marks['root_released']=time.monotonic_ns()
        else:marks['root_release_deferred_until_stationary']=True
        assert not any(v.session_locked for _,v in observations),'Native81 session locked in normal case'
        assert decision['reason']in('finite_complete','broker_cutoff_observed'),decision
        assert decision['reason']==('broker_cutoff_observed'if c['cutoff_expected']else'finite_complete')
        result.update(passed=True,final_off=True)
    except BaseException as ex:
        result.update(error=repr(ex),traceback=traceback.format_exc())
    finally:
        armed=False;emergency('exception_or_cleanup')
        deadline=time.monotonic()+2.15
        while time.monotonic()<deadline:pump()
        if os.sched_getscheduler(0)&~os.SCHED_RESET_ON_FORK!=os.SCHED_OTHER:os.sched_setscheduler(0,os.SCHED_OTHER|os.SCHED_RESET_ON_FORK,os.sched_param(0))
        gc.enable();write(O/'SERIALIZATION-BEGIN.json',dict(at=time.monotonic_ns()))
        result.update(decision=decision,marks=marks,begin=begin,source_begin=source_begin,baseline=baseline,source_count=len(targets),logical_count=len(logical),final_off=off())
        for name,value in [('RESULT',result),('TARGETS',targets),('LOGICAL',logical),('CONTROLS',controls),('WIRES',wires),('RX',rx),('STATES',[dict(at=at,axis=a,value=message_to_ordereddict(v))for at,a,v in state_rows]),('COMPLETIONS',[dict(at=at,value=message_to_ordereddict(v))for at,v in tx]),('OUTPUT81',[dict(at=at,value=message_to_ordereddict(v))for at,v in observations]),('BROKER',[dict(at=at,value=message_to_ordereddict(v))for at,v in bus])]:write(O/(name+'.json'),value)
        node.destroy_node();rclpy.shutdown()
    if not result['passed']:raise RuntimeError(result.get('error','failed'))
    print(dict(passed=True,decision=decision['reason'],targets=len(targets),logical=len(logical)),flush=True)

if __name__=='__main__':
    path,digest=sys.argv[1:];payload=Path(path).read_bytes();assert hashlib.sha256(payload).hexdigest()==digest;run(json.loads(payload))
