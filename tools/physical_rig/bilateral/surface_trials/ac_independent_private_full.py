"""Full real-producer/parent/monitor private DDS fixture, with fake motor I/O.

Fake positions follow the target with a bounded kinematic slew. This is a process/protocol test,
not a mechanical, force, stability, latency guarantee, or hardware qualification.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import struct
import sys
import time
from ac_independent_io import Child,require
from ac_independent_prepare import ref
from ac_independent_binding import contract_digest
from ac_independent_exchange import expected_configuration
from ac_independent_proof import A_TARGET,A_CODES,ZERO,REJECT_DISABLED
from c26_base import FIRST
from withdrawn_target_reply import WithdrawnTargetReply
from test_ac_independent_proof import config,encode


def fake_driver(config_path,output):
    require(os.environ.get('ROS_DOMAIN_ID')=='214'and os.environ.get('ROS_LOCALHOST_ONLY')=='1',
            'Isolated full fixture domain214 required')
    c=json.loads(Path(config_path).read_text());sources={1:c['a_source'],3:c['c_source']}
    # Diagnostic scope: change only this fake driver's publication mode. The
    # real producers and both observers keep the coordinator's environment.
    if c.get('private_driver_publication')=='asynchronous':
        os.environ['RMW_FASTRTPS_PUBLICATION_MODE']='ASYNCHRONOUS'
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorRequest,MotorReply,MotorSetpoint,MotorPositionObservation,BilateralState
    from can_bus.msg import Frame,Status
    rclpy.init();n=Node('ac_fake_protocol_drivers',start_parameter_services=False,enable_rosout=False)
    executor=SingleThreadedExecutor();executor.add_node(n)
    qos=QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE)
    publication_stalls=[]
    class TimedPublisher:
        def __init__(self,typ,topic):
            self.topic=topic;self.publisher=n.create_publisher(typ,topic,qos)
        def get_subscription_count(self):return self.publisher.get_subscription_count()
        def publish(self,msg):
            begin=time.monotonic()
            try:self.publisher.publish(msg)
            finally:
                end=time.monotonic()
                if end-begin>.020:publication_stalls.append(dict(topic=self.topic,begin=begin,end=end,duration=end-begin))
    tx=TimedPublisher(Frame,'/can/main/tx_observed');rx=TimedPublisher(Frame,'/can/main/rx')
    bus=TimedPublisher(Status,'/can/main/status');legacy=TimedPublisher(BilateralState,'/bilateral_control/state')
    legacy_queries={a:TimedPublisher(MotorRequest,f'/motor_{a}/control')for a in (1,2)}
    pubs={a:(TimedPublisher(MotorState,f'/motor_{a}/state'),TimedPublisher(MotorFeedback,f'/motor_{a}/feedback'),
             TimedPublisher(MotorReply,f'/motor_{a}/control_result'),
             TimedPublisher(MotorPositionObservation,f'/motor_{a}/position_observation'))for a in (1,2,3)}
    data={a:dict(enabled=False,active=False,neutral=False,source='',sequence=0,accepted=0,target=None,
                 position=float(c['origins'][str(a)]),velocity=0.,native_count=0,targets=0,rejections=0,first_target=None,last_target=None)
          for a in (1,2,3)}
    controls=[];bad=[];subscriptions=[];raw_counts={'TX':0,'RX':0};feedback_count=0
    transport_started = None
    active_since=active_notice=injected=None
    startup_matched=None
    fault=c.get('private_fault','none')
    pending_capabilities=[];delayed_capabilities=[]
    full_caps=None
    if c.get('private_capabilities_template'):
        item=c['private_capabilities_template'];require(ref(item['path'])==item,'Capability template changed')
        full_caps=json.loads(Path(item['path']).read_text())['axes']
        from rosidl_runtime_py.set_message import set_message_fields

    def frame(axis,raw,kind='TX'):
        msg=Frame(can_id=axis,received_steady=time.monotonic_ns(),length=8,data=list(bytes.fromhex(raw)))
        msg.header.stamp=n.get_clock().now().to_msg();(tx if kind=='TX'else rx).publish(msg)
        raw_counts[kind]+=1;return msg.received_steady

    def result(axis,request,success,message='',kind=None):
        nonlocal injected
        if fault=='neutral_reply_3' and axis==3 and request.operation==10 and data[3]['enabled']:
            injected=dict(type=fault,time=time.monotonic(),axis=axis,request_id=request.request_id)
            return
        r=MotorReply(client_id=request.client_id,request_id=request.request_id,
                     kind=request.kind if kind is None else kind,success=success,message=message,state=1 if success else 2,operation_id=1)
        r.header.stamp=n.get_clock().now().to_msg();pubs[axis][2].publish(r)

    def control(axis,msg):
        nonlocal injected
        now=time.monotonic();controls.append(dict(axis=axis,kind=msg.kind,operation=msg.operation,source=msg.client_id,
                                                request_id=msg.request_id,time=now))
        if msg.kind==4:
            if fault=='capability_reply_2' and axis==2 and msg.client_id==c['stop_sources'][0]:
                injected=dict(type=fault,time=now,axis=axis,request_id=msg.request_id)
                return
            r=MotorReply(client_id=msg.client_id,request_id=msg.request_id,kind=4,success=True,ready=True,
                         simulated=False,name='motor_'+str(axis),profile='j4310_v12',backend='serial',control_rate=500.,modes=[1,2,3,4])
            if full_caps is not None:
                template=copy.deepcopy(full_caps[str(axis)])
                template.update(client_id=msg.client_id,request_id=msg.request_id,kind=4)
                set_message_fields(r,template)
            for k,v in expected_configuration(axis).items():setattr(r.configuration,k,v)
            r.header.stamp=n.get_clock().now().to_msg()
            delay=c.get('private_capability_delay_s',0.)
            if delay and axis==2 and msg.client_id==c['stop_sources'][0]:
                # Schedule from the stamped reply, after constructing its full payload.
                created=time.monotonic()
                pending_capabilities.append((created+delay,created,axis,r))
            else:pubs[axis][2].publish(r)
            return
        if msg.kind!=2 or msg.operation not in (1,2,10):bad.append('Unexpected operation kind');result(axis,msg,False,'Unexpected operation');return
        d=data[axis]
        if msg.operation==1:
            if axis==2 or msg.client_id!=sources.get(axis) or d['enabled']:
                bad.append('Invalid ENABLE');result(axis,msg,False,'Invalid ENABLE');return
            frame(axis,ZERO);frame(axis,'fffffffffffffffc')
            d.update(enabled=True,neutral=False,active=False,source='',target=None,sequence=0,accepted=0)
        elif msg.operation==2:
            if msg.client_id not in c['stop_sources']+[sources.get(axis,'')]:bad.append('Unexpected DISABLE source')
            frame(axis,'fffffffffffffffd');d.update(enabled=False,active=False,source='',neutral=False,sequence=0,accepted=0)
        else:
            if msg.client_id!=sources.get(axis):bad.append('Unexpected NEUTRAL source')
            d.update(active=False,source='',neutral=True,sequence=0,accepted=0)
            if d['enabled']:frame(axis,ZERO)
        result(axis,msg,True)

    def target(axis,msg):
        d=data[axis];now=time.monotonic();d['targets']+=1
        d['first_target']=now if d['first_target']is None else d['first_target'];d['last_target']=now
        if axis==2 or msg.client_id!=sources.get(axis):bad.append('Unexpected target axis/source')
        success=d['enabled']and not d['neutral']
        if success:
            if msg.sequence<=d['accepted']:bad.append('Target sequence did not advance')
            d.update(active=True,source=msg.client_id,sequence=msg.sequence,accepted=msg.sequence,
                     target={k:getattr(msg.target,k)for k in ('mode','position','velocity','kp','kd','torque')})
        else:d['rejections']+=1
        r=MotorReply(client_id=msg.client_id,request_id=msg.request_id,target_sequence=msg.sequence,kind=11,
                     success=success,message=''if success else WithdrawnTargetReply.MESSAGE if d['enabled']and d['neutral']else REJECT_DISABLED)
        r.header.stamp=n.get_clock().now().to_msg();pubs[axis][2].publish(r)

    for a in (1,2,3):
        subscriptions.append(n.create_subscription(MotorRequest,f'/motor_{a}/control',lambda msg,a=a:control(a,msg),qos))
        subscriptions.append(n.create_subscription(MotorSetpoint,f'/motor_{a}/target',lambda msg,a=a:target(a,msg),qos))
    os.set_blocking(0,False);print(json.dumps(dict(type='READY')),flush=True)
    boot=last=time.monotonic();due=boot;max_cycle=0.;cycles=0
    try:
        while time.monotonic()-boot<65.:
            # Bound callback draining, then preserve the fake500Hz acquisition cadence.
            for _ in range(12):
                executor.spin_once(timeout_sec=0.)
                if time.monotonic()>=due:break
            try:
                if os.read(0,128):break
            except BlockingIOError:pass
            now=time.monotonic()
            while pending_capabilities and pending_capabilities[0][0]<=now:
                due_reply,created,axis,reply=pending_capabilities.pop(0)
                pubs[axis][2].publish(reply)
                delayed_capabilities.append(dict(axis=axis,created=created,published=now,delay=now-created))
            if now<due:
                time.sleep(min(.0001,due-now));continue
            dt=now-last;last=now;max_cycle=max(max_cycle,dt);cycles+=1;due+=.002
            if due<now-.010:due=now+.002  # Do not fabricate historical acquisitions after a host stall.
            if active_since is None and all(data[a]['active'] for a in (1,3)):active_since=now
            if startup_matched is None and pubs[1][1].get_subscription_count()>=3:startup_matched=now
            if active_since is not None and active_notice is None and now-active_since>=.75:
                active_notice=now
                print(json.dumps(dict(type='ACTIVE',time=now)),flush=True)
                if fault in ('source_loss','feedback_3'):
                    injected=dict(type=fault,time=now)
            disrupting=injected is not None and now-injected['time']<.1
            if data[3]['active']:
                # DDS callbacks may deliver several target steps together. A
                # teleport followed by division by a short catch-up cycle makes
                # a fictitious velocity spike. Use a simple kinematic follower
                # whose reported velocity is the actual synthetic displacement
                # divided by elapsed time. This is not a mechanical model.
                step=data[3]['target']['position']-data[3]['position']
                step=max(-.2*dt,min(.2*dt,step))
                q=data[3]['position']+step;v=step/dt
                data[3].update(position=q,velocity=v)
                qa=c['origins']['1']-(q-c['origins']['3'])
                data[1].update(position=qa,velocity=(qa-data[1]['position'])/dt)
            else:
                for a in (1,3):data[a]['velocity']=0.
            feedback_count+=1
            # Parent and monitor each own a raw helper; JSON recorder has no duplicate raw readers.
            if transport_started is None and tx.get_subscription_count()>=2 and rx.get_subscription_count()>=2:
                transport_started = dict(time=now, tx_readers=tx.get_subscription_count(), rx_readers=rx.get_subscription_count())
            for a in (1,2,3):
                d=data[a]
                if d['enabled']:
                    if d['active']:
                        t=d['target'];pc=int((t['position']+12.5)*65535/25);vc=int((t['velocity']+50)*4095/100)
                        codes=(pc,vc,int(t['kp']*4095/500),int(t['kd']*4095/5),int((t['torque']+10)*4095/20))
                        frame(a,encode(codes))
                    else:frame(a,ZERO)
                # Disabled physical drivers keep querying feedback. This fake query
                # also supplies continued read-only TX coverage to both IPC readers.
                if transport_started is not None:
                    frame(0x7ff,bytes([a,0,0xcc,0,0,0,0]).hex())
                pos=(d['position']+12.5)%25-12.5;pc=max(0,min(65535,round((pos+12.5)*65535/25)))
                vc=max(0,min(4095,round((d['velocity']+50)*4095/100)));tc=2047
                raw=bytes([a|(16 if d['enabled']else 0),pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,23,22]).hex()
                ns=frame(0,raw,'RX') if transport_started is not None else time.monotonic_ns()
                sample=ns*1e-9
                native=-12.5+pc*25/65535;velocity=-50+vc*100/4095;torque=-10+tc*20/4095
                position=d['position']+(native-pos)
                fb=MotorFeedback(motor_id=a,feedback_count=feedback_count,receive_time=sample,position=position,native_position=native,
                    absolute_position=position,absolute_position_valid=True,velocity=velocity,torque=torque,
                    mos_temperature=23,rotor_temperature=22,target_active=d['active'],applied_target_sequence=d['sequence'])
                startup_skip = (fault=='recorder_startup_gap' and injected is None and a==1
                                and not d['enabled'] and startup_matched is not None and now-startup_matched>=.050)
                if startup_skip:
                    injected=dict(type=fault,time=now,axis=a,skipped_feedback_count=feedback_count)
                if not startup_skip and not (disrupting and fault=='feedback_3' and a==3):pubs[a][1].publish(fb)
                s=MotorState(motor_id=a,master_id=0,phase=2 if d['enabled']else 0,status=int(d['enabled']),ready=True,mode=1,
                    simulated=False,feedback_fresh=True,feedback_receive_time=sample,feedback_count=feedback_count,
                    direction=1.,software_offset=0.,pmax=12.5,vmax=50.,tmax=10.,absolute_position_valid=True,
                    position=position,native_position=native,absolute_position=position,velocity=velocity,torque=torque,
                    mos_temperature=23,rotor_temperature=22,target_active=d['active'],active_source=d['source'],
                    accepted_target_sequence=d['accepted'],applied_target_sequence=d['sequence'],
                    output_inhibited=d['enabled']and d['neutral'],error='Source requested neutral output'if d['enabled']and d['neutral']else'')
                if d['active']:
                    for k,v in d['target'].items():setattr(s.active_target,k,v)
                if disrupting and fault=='source_loss' and a==3:
                    s.active_source='';s.target_active=False
                s.header.stamp=n.get_clock().now().to_msg();pubs[a][0].publish(s)
                if a in (1,3)and d['active']and cycles%4==0:
                    d['native_count']+=1;complete=time.monotonic_ns();v=struct.unpack('<f',struct.pack('<f',d['position']))[0]
                    o=MotorPositionObservation(state=1,valid=True,source_id=d['source'],motor_id=a,task_id=0,
                        observation_id=d['native_count'],observation_epoch=1,bus_epoch=1,profile='j4310_v12',
                        direction=1.,software_offset=0.,mapping_p=12.5,mapping_v=50.,mapping_t=10.,
                        raw_value=struct.unpack('<I',struct.pack('<f',v))[0],native_position=v,
                        requested_steady=complete-4000,tx_steady=complete-3000,rx_steady=complete-2000,completed_steady=complete-1000,
                        missed_slots=0,completed_count=d['native_count'])
                    o.header.stamp=n.get_clock().now().to_msg();pubs[a][3].publish(o)
            if cycles%10==0:
                b=Status(epoch=1,ready=True,endpoint_ready=True,clients=3,client_names=['a','b','c'],client_tokens=['1','2','3'],
                         client_faults=[False]*3,client_quiet=[True]*3,client_rx_ready=[True]*3,tx_count=raw_counts['TX'],rx_count=raw_counts['RX'])
                b.header.stamp=n.get_clock().now().to_msg();bus.publish(b)
                b=BilateralState(phase=0,stop_confirmed=True,controller_source='bilateral_b38c17e24969a0fc',command_count=10637)
                b.header.stamp=n.get_clock().now().to_msg();legacy.publish(b)
            if cycles%500==0:
                for a,pub in legacy_queries.items():
                    query=MotorRequest(client_id=c['legacy_witness']['controller_source'],kind=4,
                        request_id=600000+cycles+a,valid_for=.3)
                    query.header.stamp=n.get_clock().now().to_msg();pub.publish(query)
    finally:
        executor.remove_node(n);executor.shutdown();n.destroy_node();rclpy.shutdown()
        report=dict(controls=controls,bad=bad,cycles=cycles,max_cycle=max_cycle,raw_counts=raw_counts,axes=data,
                    transport_started=transport_started,injected=injected,active_notice=active_notice,
                    delayed_capabilities=delayed_capabilities,publication_stalls=publication_stalls,
                    publication_mode=os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE','default'))
        Path(output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(type='DONE',bad=bad)),flush=True)


def coordinate(args):
    require(os.environ.get('ROS_DOMAIN_ID')=='214'and os.environ.get('ROS_LOCALHOST_ONLY')=='1'and 'LD_PRELOAD'not in os.environ,
            'Private domain214/no preload required')
    out=args.output;out.mkdir();w=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
    c=config();c['a_source']='identify_private_A_93';c['c_source']='identify_private_C_93'
    for item in c['bus_identity']['clients']:item['token']=str(item['token'])
    c['origins']={'1':6.2535786628723145,'2':-334.4351312380084,'3':FIRST['position']}
    c['native_entry']={a:dict(position=c['origins'][str(a)],tolerance=25/65535)for a in (1,3)}
    a=w/'session100-A-stream-build001';cp=w/'session80-unloaded-stream-build002'
    c.update(protocol='ac_independent_damping_v1',session='private_full_93',private_domain=214,hardware_admission=False,
             private_fault=args.fault,private_capability_delay_s=args.capability_delay,
             private_driver_publication=args.driver_publication,
             output=str(out/'parent'),monitor=ref(args.source/'ac_independent_monitor.py'),
             software={p.name:ref(p)for p in args.source.glob('*.py')},
             raw_reader=ref(args.source/'ac_raw_capture.py'),
             raw_rx=ref(w/'raw-observer-build/build/raw_rx_observer'),raw_tx=ref(w/'surface19-raw-tx-build/build/raw_tx_observer'),
             producers={'A':dict(binary=ref(a/'build/rig_plan_stream'),plan=ref(a/'source/A-plan.csv')),
                        'C':dict(binary=ref(cp/'build/rig_plan_stream'),plan=ref(args.source/'C-plan.csv'))})
    c['recorder_command']=[sys.executable,'-B',str(args.source/'ac_independent_recorder.py'),'--output',str(out/'parent/data'),
        '--duration','60','--raw-capture-by-observers','--target-source',c['a_source'],'--target-axes','1','--controller-namespace','/bilateral_control',
        '--controller-source',c['legacy_witness']['controller_source'],'--c-target-source',c['c_source']]
    if args.full_capabilities_template:
        c['private_capabilities_template']=ref(args.full_capabilities_template)
    c['contract']=contract_digest(c);config_path=out/'config.json';config_path.write_text(json.dumps(c,indent=2)+'\n')
    driver=parent=None;error=None;records={};injection=None;parent_stopped=False
    try:
        driver=Child([sys.executable,'-B',str(Path(__file__).resolve()),'--fake-driver',str(config_path),'--driver-output',str(out/'driver.json')],out,'driver')
        def pump():
            nonlocal injection,parent_stopped
            if driver:driver.drain()
            if parent:parent.drain()
            if parent and driver.milestone('ACTIVE') and injection is None and args.fault in ('producer_exit','parent_stall'):
                if args.fault=='parent_stall':
                    parent.process.send_signal(signal.SIGSTOP);parent_stopped=True
                    injection=dict(type=args.fault,time=time.monotonic(),pid=parent.process.pid)
                else:
                    proc=Path('/proc')/str(parent.process.pid)
                    pids=(proc/'task'/str(parent.process.pid)/'children').read_text().split()
                    found=[]
                    for pid in pids:
                        child=Path('/proc')/pid
                        argv=(child/'cmdline').read_bytes().split(b'\0')
                        if b'--client' in argv and c['a_source'].encode() in argv:
                            require(child.joinpath('exe').resolve()==Path(c['producers']['A']['binary']['path']), 'Unexpected A child executable')
                            found.append((int(pid),child.joinpath('stat').read_text().split(') ')[1].split()[19]))
                    require(len(found)==1,'Exactly one private A producer required')
                    pid,start=found[0]
                    require((Path('/proc')/str(pid)/'stat').read_text().split(') ')[1].split()[19]==start,'A child PID reused')
                    os.kill(pid,signal.SIGKILL)
                    injection=dict(type=args.fault,time=time.monotonic(),pid=pid,start_ticks=start)
            if parent_stopped and time.monotonic()-injection['time']>=2.8:
                parent.process.send_signal(signal.SIGCONT);parent_stopped=False
                injection['resumed']=time.monotonic()
        def wait(predicate,deadline):
            while not predicate():
                require(time.monotonic()<deadline,'Full fixture deadline');pump();time.sleep(.0005)
            pump()
        wait(lambda:driver.milestone('READY')is not None,time.monotonic()+3.)
        parent=Child([sys.executable,'-B',str(args.source/'ac_independent_parent.py'),'--config',str(config_path),'--private'],out,'parent')
        wait(lambda:parent.process.poll()is not None,time.monotonic()+55.)
    except BaseException as e:error=repr(e)
    finally:
        if parent_stopped:
            parent.process.send_signal(signal.SIGCONT);parent_stopped=False
        if parent:records['parent']=parent.reap(lambda:None,timeout=1.)
        if driver:
            try:driver.send('STOP\n')
            except Exception:pass
            records['driver']=driver.reap(lambda:None,timeout=2.)
    result=dict(error=error,records=records,injection=injection,fault=args.fault,hardware_admission=False,source=ref(Path(__file__)),private_domain=214,
                scope='Fake positions with 0.2 rad/s kinematic slew; real producer/parent/monitor/recorder process protocol only.')
    try:
        require(error is None,error)
        r=json.loads((out/'parent/RESULT.json').read_text());d=json.loads((out/'driver.json').read_text())
        mon=json.loads((out/'parent/monitor-result.json').read_text())
        require(records['driver']['returncode']==0 and not d['bad'],'Fake driver failed')
        require(d['axes']['2']['targets']==0 and not any(x['axis']==2 and x['operation']==1 for x in d['controls']), 'B target/enable occurred')
        # A SIGSTOP parent cannot drain its own loss-detecting raw pipes. That
        # evidence must remain unqualified; the independent monitor must prove
        # the entire stop before the parent is resumed.
        observers=(mon,) if args.fault=='parent_stall' else (r,mon)
        for observer in observers:
            require(observer['proof']['off']['duration'] is not None and observer['proof']['off']['duration']>=2
                    and observer['proof']['off']['failure'] is None,'Independent off tail missing/invalid')
            require(not observer['cleanup_errors'] and not observer['closure']['errors']
                    and all(v['returncode']==0 for v in observer['closure']['raw'].values()),'Observer/helper cleanup failed')
        recorded_end={a:None for a in (1,2,3)}
        with (out/'parent/data/feedback.jsonl').open()as stream:
            for line in stream:
                row=json.loads(line);recorded_end[row['axis']]=row['receive_time']
        latest_tail=max(v['proof']['off']['tail_finished']for v in observers)
        require(all(t is not None and t>=latest_tail-.020 for t in recorded_end.values()),
                'Recorder stopped before an independently qualified tail ended')
        require(len(r['children'])==4 and all(not v['signals'] for v in r['children'].values()),'Parent child cleanup incomplete')
        from ac_raw_capture_audit import audit as capture_audit
        capture_audit(out/'parent',out/'CAPTURE-AUDIT.json',
            roles=('monitor',)if args.fault=='parent_stall'else('parent','monitor'),require_full=args.fault=='none')
        if args.fault!='none':
            trigger=d['injected'] if args.fault in ('source_loss','feedback_3','capability_reply_2','neutral_reply_3','recorder_startup_gap') else injection
            require(trigger is not None and records['parent']['returncode']==1 and not r['completed'] and not mon['success'], 'Fault was not injected and rejected')
            reasons=[r['proof']['failure'] or r.get('failure') or '',mon['proof']['failure'] or '']
            expected={'source_loss':'Active source/state lost','feedback_3':'freshness lost',
                      'producer_exit':'A producer exited without DONE','parent_stall':'Parent heartbeat200ms expired',
                      'capability_reply_2':'Fixed parent wait deadline','neutral_reply_3':'C zero and source ACK unproved by event+4ms',
                      'recorder_startup_gap':'Recorder refused enable'}[args.fault]
            require(any(expected.lower() in reason.lower() for reason in reasons),'Unrelated failure preceded intended fault: '+repr(reasons))
            for observer in (r,mon):
                require(observer['proof']['emergency']>=trigger['time'],'Stop preceded fault injection')
            if args.fault=='capability_reply_2':
                require(r['proof']['armed'] is None and mon['proof']['armed'] is None and not any(x['kind']==2 and x['operation']==1 for x in d['controls']),'Missing capability reply allowed ARM/ENABLE')
            if args.fault=='recorder_startup_gap':
                require(r['proof']['armed'] is None and mon['proof']['armed'] is None and not any(x['kind']==2 and x['operation']==1 for x in d['controls']), 'Startup recording gap allowed ARM/ENABLE')
                recorder=json.loads((out/'parent/data/recorder-result.json').read_text())
                require(not recorder['qualified'] and recorder['arm_recording_qualification'] is None
                        and recorder['arm_recording_rejection'] is not None
                        and recorder['feedback_evidence']['1']['counter']['feedback_count']['missing']==1,
                        'Startup missing sample was not retained and rejected')
            if args.fault=='feedback_3':
                require(any(v['proof']['emergency_feedback_gaps'] for v in (r,mon)), 'Missing explicit feedback recovery gap')
            if args.fault=='parent_stall':
                require(mon['proof']['finished']<injection['resumed']
                        and mon['proof']['emergency']-injection['time']<.25,'Independent stop depended on resumed parent')
                require(r['proof']['off']['duration'] is None
                        and all(v['returncode']==1 for v in r['closure']['raw'].values()),'Stalled parent loss was not exposed')
            result['passed']=True
            result['fault_evidence']=dict(trigger=trigger,reasons=reasons,off_durations=[v['proof']['off']['duration']for v in (r,mon)],
                qualified_observers=['monitor']if args.fault=='parent_stall'else['parent','monitor'])
            (out/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
            print(json.dumps(dict(passed=True,fault=args.fault)),flush=True)
            return 0
        require(records['parent']['returncode']==0,'Unexpected full fixture parent exit')
        if args.capability_delay:
            require(len(d['delayed_capabilities'])==1,'Missing isolated delayed B capability reply')
            delayed=d['delayed_capabilities'][0]
            require(delayed['delay']>=args.capability_delay and
                    all(x['time']>=delayed['published']for x in d['controls']if x['kind']==2 and x['operation']==1),
                    'ENABLE preceded delayed startup capability reply')
            for observer in (r,mon):
                reply=observer['proof']['capabilities']['pairs']['2']['reply']['row']
                require(args.capability_delay<=(reply['source_now_ns']-reply['source_stamp_ns'])*1e-9<.3,
                        'Delayed startup source-clock path not covered')
        require(r['completed']and not d['bad'],'Parent protocol incomplete or fake driver rejected input')
        require(all(all(v['proof']['legacy_capability_traffic'][kind][str(a)]>=25 for kind in ('requests','replies')for a in (1,2))
                    for v in (r,mon)), 'Missing active legacy read-only capability traffic')
        require(d['axes']['2']['targets']==0 and not d['axes']['2']['enabled'],'B target/enable occurred')
        require(r['proof']['capabilities']['pairs'].keys()=={'1','2','3'},'Parent capability proof incomplete')
        require(mon['success']and mon['proof']['capabilities']['pairs'].keys()=={'1','2','3'},'Monitor capability proof incomplete')
        require(all(v['proof']['off']['duration']>=2 and v['proof']['c']['native80']['qualified']for v in [r,mon]),'Full native/tail evidence missing')
        recorder=json.loads((out/'parent/data/recorder-result.json').read_text())
        require(recorder['success']and recorder['qualified'],'Recorder continuity failed')
        for axis,source in [(1,c['a_source']),(3,c['c_source'])]:
            summary=json.loads((out/'parent'/('A-summary.json'if axis==1 else'C-summary.json')).read_text())
            seq=recorder['source_evidence'][str(axis)+':'+source]['sequence']['producer']
            expected=summary['axes'][str(axis)]['probe_count']+summary['axes'][str(axis)]['arm_commands']+summary['axes'][str(axis)]['plan_commands']
            require(seq['first']==1 and seq['last']==seq['count']==expected,'Recorder missing producer target')
        result['passed']=True
    except BaseException as e:result['passed']=False;result['audit_error']=repr(e)
    (out/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],error=error,audit_error=result.get('audit_error'))),flush=True)
    return 0 if result['passed']else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--fake-driver');ap.add_argument('--driver-output')
    ap.add_argument('--fault',choices=['none','source_loss','feedback_3','producer_exit','parent_stall','capability_reply_2','neutral_reply_3','recorder_startup_gap'],default='none')
    ap.add_argument('--capability-delay',type=float,choices=(0.,.17),default=0.)
    ap.add_argument('--driver-publication',choices=('inherited','asynchronous'),default='inherited')
    ap.add_argument('--full-capabilities-template',type=Path);ap.add_argument('--source',type=Path);ap.add_argument('--output',type=Path);args=ap.parse_args()
    if args.fake_driver:fake_driver(args.fake_driver,args.driver_output)
    else:raise SystemExit(coordinate(args))
