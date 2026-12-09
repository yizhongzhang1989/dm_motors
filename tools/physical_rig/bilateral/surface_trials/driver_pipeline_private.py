"""Exact-driver active DDS diagnostic on an isolated simulated CAN bus.

This never admits physical hardware. Two finite target processes and independent
readers exercise the production driver's queues; the simple simulated motor is
not a physical model or a release/stability qualification.
"""
import argparse
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time


def write(path,value):
    with Path(path).open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n')


def checked(ref):
    p=Path(ref['path']);assert p.is_absolute() and hashlib.sha256(p.read_bytes()).hexdigest()==ref['sha256']
    return p


def context(config,name):
    assert os.environ.get('ROS_DOMAIN_ID')=='209'
    assert config['private_domain']==209 and config['namespace']=='/driver_pipeline95'
    assert config['bus']==config['namespace']+'/can/main'
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    rclpy.init();node=Node(name+'_'+str(os.getpid()),start_parameter_services=False,enable_rosout=False)
    qos=lambda reliable,depth=4096:QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
    return rclpy,node,qos


def producer(c,out,axis):
    from dm_motor_interfaces.msg import MotorSetpoint,MotorTarget
    assert axis in(1,3)
    rclpy,node,qos=context(c,'private_target')
    pub=node.create_publisher(MotorSetpoint,c['namespace']+f'/motor_{axis}/target',qos(True))
    source=f'private_pipeline_{axis}';records=[];error=None;seq=0;missed=0
    try:
        end=time.monotonic()+10.
        # Two diagnostic readers plus the actual motor's target subscription.
        # A match with a diagnostic reader alone does not establish driver input.
        while pub.get_subscription_count()<3:
            assert time.monotonic()<end,'Target discovery timeout'
            rclpy.spin_once(node,timeout_sec=.002)
        write(out/'READY.json',dict(pid=os.getpid(),axis=axis))
        assert select.select([sys.stdin],[],[],10.)[0]
        assert os.read(0,32)==b'GO\n'
        start=time.monotonic();due=start;end=start+22.
        while time.monotonic()<end:
            if select.select([sys.stdin],[],[],0)[0]:break
            now=time.monotonic()
            if now<due:time.sleep(min(.00015,due-now));continue
            seq+=1
            # Small fixed waveform generates genuine target/native traffic only
            # on the explicit simulated endpoint. No mechanical claim follows.
            target=MotorTarget(mode=1,position=.02*math.sin(2*math.pi*.2*(now-start)) if axis==3 else 0.,
                kp=20. if axis==3 else 0.,kd=.2 if axis==3 else 1.,torque=.012210012210012 if axis==1 else 0.)
            msg=MotorSetpoint(client_id=source,request_id=seq,sequence=seq,valid_for=.05,target=target)
            msg.header.stamp=node.get_clock().now().to_msg()
            before=time.monotonic();pub.publish(msg);after=time.monotonic()
            records.append(dict(sequence=seq,before=before,after=after))
            due+=.002
            if after-due>.004:
                missed+=int((after-due)/.002);due=after+.002
    except BaseException as e:error=repr(e)
    finally:
        node.destroy_node();rclpy.shutdown()
        write(out/'RESULT.json',dict(error=error,axis=axis,source=source,records=records,missed_schedule_slots=missed))
    return int(error is not None)


def reader(c,out,role):
    from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorReply,MotorSetpoint,MotorPositionObservation
    from can_bus.msg import Frame,TxFrame
    rclpy,node,qos=context(c,'private_'+role);subs=[];records=[];error=None
    def emit(kind,**row):
        assert len(records)<400000,'Bounded trace full'
        records.append(dict(kind=kind,callback=time.monotonic(),**row))
    def add(typ,topic,callback,reliable=False):
        sub=node.create_subscription(typ,topic,callback,qos(reliable));subs.append((sub,callback))
    def native(a,m):
        emit('native',axis=a,observation_id=m.observation_id,valid=m.valid,source=m.source_id,
             requested=m.requested_steady,tx=m.tx_steady,rx=m.rx_steady,completed=m.completed_steady,
             missed=m.missed_slots,epoch=m.observation_epoch)
    def feedback(a,m):
        emit('feedback',axis=a,acquired=m.receive_time,count=m.feedback_count,active=m.target_active,applied=m.applied_target_sequence)
    def state(a,m):
        assert m.simulated,'Reader observed a nonsimulated driver'
        emit('state',axis=a,acquired=m.feedback_receive_time,count=m.feedback_count,active=m.target_active,
             cycles=m.control_cycle_count,period_ms=m.period_ms,status=m.status,accepted=m.accepted_target_sequence)
    def reply(a,m):
        if m.client_id.startswith('private_pipeline_') or m.client_id=='private_coordinator':
            age=(node.get_clock().now().nanoseconds-m.header.stamp.sec*10**9-m.header.stamp.nanosec)*1e-9
            emit('reply',axis=a,source=m.client_id,sequence=m.target_sequence,request=m.request_id,
                 reply_kind=m.kind,success=m.success,source_age=age,message=m.message)
    for a in(1,2,3):
        prefix=c['namespace']+f'/motor_{a}/'
        add(MotorState,prefix+'state',lambda m,a=a:state(a,m))
        add(MotorFeedback,prefix+'feedback',lambda m,a=a:feedback(a,m))
        # Both readers request reliable replies, as the real supervisors do.
        add(MotorReply,prefix+'control_result',lambda m,a=a:reply(a,m),True)
        # Targets stay BE in this diagnostic to isolate driver reply backpressure.
        add(MotorSetpoint,prefix+'target',lambda m,a=a:emit('target',axis=a,sequence=m.sequence,source=m.client_id))
        if a!=2:add(MotorPositionObservation,prefix+'position_observation',lambda m,a=a:native(a,m))
    def wire(m,kind):
        emit(kind,acquired=m.received_steady*1e-9,id=m.can_id,data=bytes(m.data).hex())
    add(Frame,c['bus']+'/rx',lambda m:wire(m,'RX'))
    add(Frame,c['bus']+'/tx_observed',lambda m:wire(m,'TX'))
    add(TxFrame,c['bus']+'/tx',lambda m:emit('submission',sent=m.sent_steady,sequence=m.sequence,
        priority=m.priority,id=m.frame.can_id,data=bytes(m.frame.data).hex()) if m.priority==3 else None)
    cursor=0;start=time.monotonic()
    try:
        write(out/'READY.json',dict(pid=os.getpid(),role=role))
        while time.monotonic()-start<35.:
            if select.select([sys.stdin],[],[],0)[0]:break
            empty=0
            for _ in range(128):
                sub,callback=subs[cursor];cursor=(cursor+1)%len(subs)
                with sub.handle:result=sub.handle.take_message(sub.msg_type,sub.raw)
                if result is None:empty+=1
                else:empty=0;callback(result[0])
                if empty==len(subs):break
            if empty==len(subs):time.sleep(.00015)
    except BaseException as e:error=repr(e)
    finally:
        node.destroy_node();rclpy.shutdown()
        with gzip.open(out/'trace.jsonl.gz','xt',compresslevel=1)as f:
            for r in records:f.write(json.dumps(r,separators=(',',':'))+'\n')
        write(out/'RESULT.json',dict(error=error,rows=len(records),role=role))
    return int(error is not None)


def fixture(c,out,args):
    import yaml
    from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,MotorPositionObservation
    rclpy,node,qos=context(c,'private_coordinator');children={};logs=[];states={};native={};replies=[];events=[];error=None;pause=None
    assert out.is_dir() and not (out/'RESULT.json').exists()
    def spawn(name,command,env):
        assert env['ROS_DOMAIN_ID']=='209'
        stream=(out/(name+'.log')).open('xb');logs.append(stream)
        p=subprocess.Popen(command,env=env,stdin=subprocess.PIPE,stdout=stream,stderr=stream,start_new_session=True)
        children[name]=dict(process=p,command=command,signals=[])
        write(out/(name+'-OWNED.json'),dict(pid=p.pid,command=command,private_domain=209,
            environment_sha256=hashlib.sha256(json.dumps(env,sort_keys=True).encode()).hexdigest(),
            publication_mode=env.get('RMW_FASTRTPS_PUBLICATION_MODE','default'),
            preload=env.get('LD_PRELOAD')))
        return p
    subs=[];pubs={};request_id=0
    for a in(1,2,3):
        prefix=c['namespace']+f'/motor_{a}/'
        subs.append(node.create_subscription(MotorState,prefix+'state',lambda m,a=a:states.__setitem__(a,m),qos(False,1)))
        subs.append(node.create_subscription(MotorReply,prefix+'control_result',lambda m,a=a:replies.append((a,m)) if m.client_id=='private_coordinator' else None,qos(True)))
        if a!=2:subs.append(node.create_subscription(MotorPositionObservation,prefix+'position_observation',lambda m,a=a:native.__setitem__(a,m),qos(False)))
        pubs[a]=node.create_publisher(MotorRequest,prefix+'control',qos(True,64))
    def spin_until(condition,timeout):
        end=time.monotonic()+timeout
        while not condition():
            assert time.monotonic()<end,'Condition timeout'
            assert all(v['process'].poll()is None for k,v in children.items()if k in('broker','simulator','A','B','C')),'Core child exited'
            rclpy.spin_once(node,timeout_sec=.0005)
    def operation(a,code):
        nonlocal request_id
        assert code in(1,2) and (code==2 or a in(1,3))
        assert a in states and states[a].simulated,'No simulated readiness, no operation'
        request_id+=1;m=MotorRequest(client_id='private_coordinator',request_id=request_id,valid_for=.3,kind=2,operation=code)
        m.header.stamp=node.get_clock().now().to_msg();pubs[a].publish(m)
        events.append(dict(kind='operation',axis=a,code=code,request=request_id,time=time.monotonic()))
    try:
        for job in c['jobs']:
            checked(job['binary']);param=checked(job['parameters']);env=json.loads(checked(job['environment']).read_text())
            parameters=next(iter(yaml.safe_load(param.read_text()).values()))['ros__parameters']
            if job['name']=='broker':assert parameters['backend']=='sim' and parameters['port']==''
            else:assert parameters['can_bus_namespace']==c['bus']
            namespace=c['bus'] if job['name']in('broker','simulator') else c['namespace']+f"/motor_{job['axis']}"
            assert job['command'][0]==str(checked(job['binary'])) and job['command'][-1]==str(param)
            assert '__ns:='+namespace in job['command']
            if args.async_drivers and job['name']in('A','C'):env['RMW_FASTRTPS_PUBLICATION_MODE']='ASYNCHRONOUS'
            if c.get('timing_library') and job['name']in('A','C'):
                assert 'LD_PRELOAD'not in env
                (out/'hooks').mkdir(exist_ok=True)
                env['LD_PRELOAD']=str(checked(c['timing_library']))
                env['DM_PRIVATE_TIMING_DIR']=str(out/'hooks')
            spawn(job['name'],job['command'],env)
        spin_until(lambda:len(states)==3 and all(s.ready and s.simulated and s.status==0 and s.phase==0 and s.feedback_fresh for s in states.values()),12.)
        write(out/'READY-STATES.json',{str(a):dict(simulated=s.simulated,phase=s.phase,status=s.status,control_rate=s.control_rate)for a,s in states.items()})
        for role in('observer','independent'):
            folder=out/role;folder.mkdir()
            spawn(role,[sys.executable,'-B',__file__,'--config',args.config,'--output',str(folder),'--role',role],dict(os.environ))
        for a in(1,3):
            folder=out/f'producer{a}';folder.mkdir()
            spawn(f'producer{a}',[sys.executable,'-B',__file__,'--config',args.config,'--output',str(folder),'--role','producer','--axis',str(a)],dict(os.environ))
        spin_until(lambda:all((out/n/'READY.json').exists()for n in('observer','independent','producer1','producer3')),10.)
        operation(1,1);operation(3,1)
        spin_until(lambda:all(states[a].phase==2 and states[a].status==1 for a in(1,3)),2.)
        for a in(1,3):children[f'producer{a}']['process'].stdin.write(b'GO\n');children[f'producer{a}']['process'].stdin.flush()
        events.append(dict(kind='STREAM_START',time=time.monotonic()))
        spin_until(lambda:all(states[a].target_active and states[a].active_source==f'private_pipeline_{a}'
            and a in native and native[a].valid and native[a].source_id==f'private_pipeline_{a}'
            and 0<=time.monotonic()-native[a].rx_steady*1e-9<.020 for a in(1,3)),3.)
        started=time.monotonic();events.append(dict(kind='ACTIVE_START',time=started));next_cap=started+1.
        while time.monotonic()-started<15.:
            rclpy.spin_once(node,timeout_sec=.0003)
            now=time.monotonic()
            assert all(v['process'].poll()is None for v in children.values()),'Diagnostic child exited'
            assert all(s.simulated for s in states.values()) and states[2].status==0
            if now>=next_cap:
                for a in(1,2):
                    request_id+=1;m=MotorRequest(client_id='private_coordinator',request_id=request_id,valid_for=.3,kind=4)
                    m.header.stamp=node.get_clock().now().to_msg();pubs[a].publish(m)
                next_cap+=1.
            if args.pause_reader and pause is None and now-started>=5.:
                p=children['observer']['process'];p.send_signal(signal.SIGSTOP);pause=dict(pid=p.pid,start=now,end=None)
                events.append(dict(kind='READER_PAUSE',time=now))
            if pause is not None and pause['end']is None and now-pause['start']>=2.8:
                children['observer']['process'].send_signal(signal.SIGCONT);pause['end']=now
                events.append(dict(kind='READER_RESUME',time=now))
        events.append(dict(kind='ACTIVE_END',time=time.monotonic()))
    except BaseException as e:error=repr(e)
    finally:
        if pause is not None and pause['end']is None:
            children['observer']['process'].send_signal(signal.SIGCONT);pause['end']=time.monotonic()
        for name in('producer1','producer3'):
            if name in children:
                p=children[name]['process']
                if p.poll()is None:
                    try:p.stdin.write(b'STOP\n');p.stdin.flush();p.wait(timeout=3.)
                    except (BrokenPipeError,subprocess.TimeoutExpired):pass
        try:
            for a in(1,2,3):
                if a in states and states[a].simulated:operation(a,2)
            spin_until(lambda:len(states)==3 and all(s.phase==0 and s.status==0 and s.feedback_fresh for s in states.values()),3.)
            tail=time.monotonic()
            while time.monotonic()-tail<2.:
                rclpy.spin_once(node,timeout_sec=.0005)
                assert all(s.simulated and s.status==0 and s.phase==0 and
                    0<=time.monotonic()-s.feedback_receive_time<.020 for s in states.values())
            events.append(dict(kind='OFF_TAIL_END',time=time.monotonic()))
        except BaseException as e:
            if error is None:error='Stop/tail: '+repr(e)
        for name in('observer','independent'):
            if name in children and children[name]['process'].poll()is None:
                try:children[name]['process'].stdin.write(b'STOP\n');children[name]['process'].stdin.flush()
                except BrokenPipeError:pass
        # Keep simulated broker/device alive until each driver shuts down.
        for name in('producer1','producer3','observer','independent','A','B','C','simulator','broker'):
            if name not in children:continue
            v=children[name];p=v['process']
            for sig,span in ((None,3.),(signal.SIGINT,2.),(signal.SIGKILL,2.)):
                if p.poll()is not None:break
                if sig is not None:p.send_signal(sig);v['signals'].append(int(sig))
                try:p.wait(timeout=span)
                except subprocess.TimeoutExpired:pass
            assert p.poll()is not None,'Owned child not reaped'
            p.stdin.close()
        node.destroy_node();rclpy.shutdown()
        for stream in logs:stream.close()
        records={k:dict(pid=v['process'].pid,returncode=v['process'].returncode,signals=v['signals'],command=v['command'])for k,v in children.items()}
        if any(v['returncode']or 9 in v['signals']for v in records.values())and error is None:error='Child failure or forced kill'
        write(out/'RESULT.json',dict(error=error,records=records,events=events,pause=pause,async_drivers=args.async_drivers,
            private_domain=209,hardware_admission=False,scope=c['scope']))
    return int(error is not None)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    p.add_argument('--role',choices=['fixture','producer','observer','independent'],default='fixture')
    p.add_argument('--axis',type=int);p.add_argument('--pause-reader',action='store_true');p.add_argument('--async-drivers',action='store_true')
    a=p.parse_args();c=json.loads(Path(a.config).read_text());o=Path(a.output)
    assert os.environ.get('ROS_DOMAIN_ID')=='209' and c['private_domain']==209
    result=fixture(c,o,a)if a.role=='fixture'else producer(c,o,a.axis)if a.role=='producer'else reader(c,o,a.role)
    raise SystemExit(result)
