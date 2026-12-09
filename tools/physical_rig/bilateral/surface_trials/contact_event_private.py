"""Live private event-to-neutral chain, with explicitly injected prepared state.

Exact parent receive/source callbacks and monitor parent-message method use the
frozen margin proof; the actual producer is a child process. Fake driver packets
and fake wire evidence exercise DDS/pipe timing, not CAN, startup, native sensor
coverage, FD/stop or physics. No driver executable or operation service is used.
"""
import argparse
import ast
import copy
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS

from contact_stream_private import Child
from large_release_measure import ref

CASES=('normal','late_event','missing_packet','late_zero')
CS='identify_contact_event_private'
AB='bilateral_contact_event_private'
BIN=25/65535


def load(directory):
    for line in (directory/'SOURCE-SHA256.txt').read_text().splitlines():
        digest,name=line.split('  ',1);assert ref(directory/name)['sha256']==digest
    sys.path.insert(0,str(directory))
    result=[]
    for name,path in [('private_frozen_parent',directory/'parent_runner.DRAFT.py'),
                      ('private_frozen_monitor',directory/'monitor/stop_monitor.DRAFT.py')]:
        spec=importlib.util.spec_from_file_location(name,path);mod=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod);result.append(mod)
    return result


def identity(axis):
    return dict(motor_id=axis,master_id=0,mode=1,simulated=False,direction=1.,software_offset=0.,
                pmax=12.5,vmax=50.,tmax=10.)


def proof_fixture(P,start):
    from contact_release_witness import ReleaseBinding
    proof=P.C26Proof(AB,CS,{a:identity(a) for a in (1,2,3)},7,start-.1,
        {1:dict(position=8.,tolerance=.0003),3:dict(position=7.,tolerance=.0003)},release_face='lower')
    # This is the explicitly declared prepared-state fixture. Startup/native
    # transactions are NOT claimed by the live event-chain test.
    proof.enable_fence=proof.arm_fence=start-.05
    proof.plan_started=start;proof.binding=ReleaseBinding(start,'lower')
    proof.native_latest={a:dict(rx_steady=round(start*1e9)) for a in (1,3)}
    return proof


class Actor:
    def __init__(self,args,role,P,M):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        from dm_motor_interfaces.msg import MotorFeedback,MotorSetpoint,MotorRequest,MotorReply
        from std_msgs.msg import String
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.args,self.role,self.P,self.M=args,role,P,M
        self.rclpy,self.types,self.convert=rclpy,NS(Feedback=MotorFeedback,Reply=MotorReply,String=String),message_to_ordereddict
        rclpy.init();self.node=Node('private_event_'+role,enable_rosout=False,start_parameter_services=False)
        reliable=QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE)
        best=QoSProfile(depth=4096,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.start=self.proof=self.env=self.proxy=None
        self.targets=[];self.controls=[];self.packets=[];self.errors=[];self.events=[]
        self.pending=[];self.count=0;self.next_packet=0.;self.zero_sent=False;self.finished=False
        self.zero_due=None;self.skipped=None;self.producer=None;self.monitor=None
        self.callback_count=[0]
        self.executor=NS(spin_once=lambda **kw:self.rclpy.spin_once(self.node,**kw))
        self.subs=[self.node.create_subscription(MotorSetpoint,'/motor_3/target',self.target,reliable),
                   self.node.create_subscription(MotorRequest,'/motor_3/control',self.control,reliable)]
        if role in ('parent','monitor'):
            self.subs += [self.node.create_subscription(MotorReply,'/motor_3/control_result',self.reply,reliable),
                self.node.create_subscription(String,'/private_event/zero',self.zero,reliable)]
            for axis in (1,2,3):
                self.subs.append(self.node.create_subscription(MotorFeedback,f'/motor_{axis}/feedback',
                    lambda message,axis=axis:self.feedback(axis,message),best))
        if role=='driver':
            self.feedback_pubs={a:self.node.create_publisher(MotorFeedback,f'/motor_{a}/feedback',best) for a in (1,2,3)}
            self.reply_pub=self.node.create_publisher(MotorReply,'/motor_3/control_result',reliable)
            self.zero_pub=self.node.create_publisher(String,'/private_event/zero',reliable)

    def setup(self,start):
        assert self.start is None;self.start=start
        if self.role not in ('parent','monitor'):return
        P,M=self.P,self.M;self.proof=proof_fixture(P,start)
        self.proxy=NS(c26=self.proof,terminal=None,failure=None,begin_at=start,sequence=-1,ping=start,arm_rejection=None)
        def stop(reason,now):self.proxy.terminal=now;self.proxy.failure=reason
        self.proxy.stop=stop
        self.proxy.tick=lambda now:M.Monitor.c_evidence(self.proxy,'tick',now)
        self.proxy.c_discovery_installed={}
        if self.role=='parent':
            env=dict(vars(P),time=time,main_count=[0],source_count=[0],received={},feedback={},
                off=P.OffProof({a:identity(a) for a in (1,2,3)},start-.1),cproof=self.proof,terminal=None,
                moving_release_event=[None],result={},passive_errors=self.errors,signaled=[None],rclpy=self.rclpy,
                trial_boot=start,process_boot=start-.1,producer=NS(send=lambda data:self.producer.send(data)),
                monitor_send=self.monitor_send,event=lambda kind,**kw:self.events.append(dict(type=kind,time=time.monotonic(),**kw)),
                message_to_ordereddict=self.convert,node=self.node,prep_diagnostic={'frozen':True})
            tree=ast.parse((self.args.supervisor/'parent_runner.DRAFT.py').read_text())
            names=('native_failure','receive','c_observe','preparation_update')
            funcs=[next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name==name) for name in names]
            exec(compile(ast.Module(body=funcs,type_ignores=[]),'<frozen-private-parent-callbacks>','exec'),env)
            self.env=env

    def monitor_send(self,kind,**values):
        row=dict(type=kind,seq=0,sent_time=time.monotonic(),**values)
        delay=.006 if self.args.case=='late_event' else 0.
        if delay:self.pending.append((time.monotonic()+delay,row))
        else:self.monitor.send(json.dumps(row)+'\n')

    def target(self,message):
        self.callback_count[0]+=1
        if message.client_id!=CS:self.errors.append('Foreign target')
        self.targets.append((message.sequence,time.monotonic()))

    def control(self,message):
        self.callback_count[0]+=1
        if message.client_id!=CS or message.kind!=2 or message.operation!=10:
            self.errors.append('Unexpected private control');return
        self.controls.append((message.request_id,time.monotonic()))
        if self.role=='driver':
            reply=self.types.Reply();reply.header.stamp=self.node.get_clock().now().to_msg()
            reply.client_id=CS;reply.request_id=message.request_id;reply.kind=2;reply.success=True
            self.reply_pub.publish(reply)
            self.zero_due=time.monotonic()+(.006 if self.args.case=='late_zero' else 0.)
        elif self.proof is not None:
            if self.env is not None:self.env['c_observe']('control_request',3,message)
            else:
                row=self.convert(message);self.source_clock(row)
                self.proof.control_request(3,row,time.monotonic())

    def source_clock(self,row):
        s=row['header']['stamp'];row['source_stamp_ns']=s['sec']*1_000_000_000+s['nanosec']
        row['source_now_ns']=self.node.get_clock().now().nanoseconds

    def reply(self,message):
        self.callback_count[0]+=1
        if self.proof is None:return
        if self.env is not None:self.env['c_observe']('reply',3,message)
        else:
            row=self.convert(message);self.source_clock(row)
            self.proof.control_reply(3,row,time.monotonic())

    def zero(self,message):
        self.callback_count[0]+=1
        row=json.loads(message.data)
        if self.proof is not None:self.proof.wire(row,time.monotonic())

    def feedback(self,axis,message):
        self.callback_count[0]+=1
        if self.proof is None:return
        now=time.monotonic()
        if self.args.case=='missing_packet' and self.role=='monitor' and axis==1 and \
                self.skipped is None and message.receive_time>=self.start+8.006:
            self.skipped=message.feedback_count;return
        row=self.convert(message)
        if message.receive_time>=self.start+7.95:self.packets.append(dict(row,arrival_time=now))
        # Freshness input for the prepared-state fixture, explicitly not RID80.
        if axis in (1,3):self.proof.native_latest[axis]={'rx_steady':round(message.receive_time*1e9)}
        if self.env is not None:self.env['receive']('feedback',axis,message)
        else:self.proof.observe_feedback(axis,row,now)

    def step(self):
        # Use the parent's bounded drain instead of imposing a one-callback
        # bottleneck on this fixture's combined 2 kHz input queue.
        self.P.service_available(self.executor,self.callback_count,time.monotonic,12,.0006)
        now=time.monotonic()
        if self.role=='driver' and self.start is not None and now>=self.next_packet:
            self.next_packet=now+.002;self.count+=1
            advance=min(12.,max(0.,(now-self.start-8.)/.002*.25))*BIN
            for axis,base,sign in ((1,8.,1),(2,-334.6786850441074,1),(3,7.,-1)):
                message=self.types.Feedback();message.motor_id=axis;message.feedback_count=self.count
                message.receive_time=now;message.position=base+sign*advance
                message.native_position=message.absolute_position=message.position;message.absolute_position_valid=True
                message.target_active=True;message.applied_target_sequence=self.count+3
                message.mos_temperature=25;message.rotor_temperature=26
                self.feedback_pubs[axis].publish(message)
        if self.role=='driver' and self.zero_due is not None and now>=self.zero_due and not self.zero_sent:
            self.zero_sent=True
            frame=dict(can_id=3,received_steady=time.monotonic_ns(),length=8,data=list(bytes.fromhex('7fff7ff0000007ff')),
                fd=False,error=False,extended=False,rtr=False)
            self.zero_pub.publish(self.types.String(data=json.dumps(frame)))
        if self.proof is not None and self.proxy.terminal is None:
            self.proxy.tick(now)
        for due,row in list(self.pending):
            if now>=due:self.monitor.send(json.dumps(row)+'\n');self.pending.remove((due,row))

    def command(self,row):
        if row['type']=='SET_START':self.setup(row['start'])
        elif row['type']=='C_RELEASE':self.M.Monitor.parent(self.proxy,row,time.monotonic())
        elif row['type']=='STOP':self.finished=True
        else:raise ValueError('Unknown private message')

    def report(self):
        return dict(role=self.role,targets=self.targets,controls=self.controls,errors=self.errors,packets=self.packets,
            skipped=self.skipped,events=self.events,proof=None if self.proof is None else self.proof.report(),
            stop_reason=None if self.proxy is None else self.proxy.failure,
            stop_time=None if self.proxy is None else self.proxy.terminal,
            callback_count=self.callback_count[0],
            parent_result=None if self.env is None else self.env['result'])

    def close(self):
        self.node.destroy_node();self.rclpy.shutdown()


def child(args,P,M):
    actor=Actor(args,args.role,P,M);os.set_blocking(0,False);buffer=b''
    print(json.dumps({'type':'READY'}),flush=True);deadline=time.monotonic()+15
    try:
        while not actor.finished and time.monotonic()<deadline:
            actor.step()
            try:buffer+=os.read(0,65536)
            except BlockingIOError:pass
            while b'\n' in buffer:
                line,buffer=buffer.split(b'\n',1);actor.command(json.loads(line))
            time.sleep(.0001)
        with (args.output/(args.role+'.json')).open('x') as f:json.dump(actor.report(),f,allow_nan=False)
        print(json.dumps({'type':'FINISHED'}),flush=True)
    finally:actor.close()


def coordinate(args,P,M):
    assert ref(args.binary)['sha256']==args.binary_sha
    args.output.mkdir();actor=Actor(args,'parent',P,M);children={};producer=None;error=None
    base=['/usr/bin/python3','-B',str(Path(__file__).resolve()),'--supervisor',str(args.supervisor),
          '--output',str(args.output),'--case',args.case]
    def pump():
        actor.step()
        for c in children.values():c.drain()
        if producer:producer.drain()
    def wait(predicate,deadline):
        while not predicate():
            assert time.monotonic()<deadline,'Combined private deadline'
            pump();time.sleep(.0001)
        pump()
    try:
        for role in ('driver','monitor','recorder'):children[role]=Child(base+['--role',role],args.output,role)
        wait(lambda:all(c.rows for c in children.values()),time.monotonic()+5)
        producer=Child([str(args.binary),'--plan',str(args.plan),'--client',CS,'--commands',str(args.output/'commands.jsonl'),
            '--summary',str(args.output/'producer-summary.json'),'--ready-timeout','2','--required-target-readers','4'],args.output,'producer')
        actor.producer=producer;actor.monitor=children['monitor']
        def milestone(kind):return next((r['value'] for r in producer.rows if r['value']['type']==kind),None)
        wait(lambda:milestone('READY') is not None,time.monotonic()+4)
        for command,kind in (('PROBE','PROBED'),('CHECK','CHECKED'),('ARM','ARMED'),('GO','START')):
            producer.send(command+'\n');wait(lambda:milestone(kind) is not None,time.monotonic()+2)
        start=milestone('START')['started'];actor.setup(start)
        for c in children.values():c.send(json.dumps(dict(type='SET_START',start=start))+'\n')
        wait(lambda:actor.env['result'].get('moving_release_event') is not None,start+9.)
        end=actor.env['result']['moving_release_event']['host_time']
        wait(lambda:time.monotonic()>=end+.03,end+.2)
        wait(lambda:producer.process.poll() is not None,end+.5)
    except BaseException as exc:error=repr(exc)
    finally:
        if producer:
            if producer.process.poll() is None:producer.send('ABORT\n')
            producer_code=producer.close()
        else:producer_code=None
        for c in children.values():
            if c.process.poll() is None:c.send('{"type":"STOP"}\n')
        codes={role:c.close() for role,c in children.items()}
        parent=actor.report();actor.close()
        with (args.output/'parent.json').open('x') as f:json.dump(parent,f,allow_nan=False)
    result=dict(case=args.case,error=error,producer_returncode=producer_code,children=codes,
        script=ref(__file__),source=ref(args.supervisor/'SOURCE-SHA256.txt'),binary=ref(args.binary),plan=ref(args.plan),
        domain=int(os.environ['ROS_DOMAIN_ID']),hardware_admission=False,
        scope='Live prepared event-to-neutral DDS/pipe chain only. Exact parent receive/source callbacks and monitor parent-message method, actual producer; synthetic feedback/native-freshness/zero. No hardware/startup/FD/stop/physics qualification.')
    with (args.output/'RESULT.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result),flush=True)
    assert error is None,error


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--role',choices=('driver','monitor','recorder'))
    p.add_argument('--case',choices=CASES,required=True);p.add_argument('--supervisor',type=Path,required=True)
    p.add_argument('--binary',type=Path);p.add_argument('--binary-sha');p.add_argument('--plan',type=Path)
    p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    os.environ['ROS_DOMAIN_ID']=str(225+CASES.index(args.case));os.environ['ROS_LOCALHOST_ONLY']='1'
    P,M=load(args.supervisor)
    child(args,P,M) if args.role else coordinate(args,P,M)
