"""Finite C activation/expiry diagnostic and an independent STOP-only monitor.

No external target publisher exists. Hardware use requires exact startup bindings,
source pins and a completed private parent/monitor validation in the configuration.
"""
from pathlib import Path
import argparse,gc,gzip,hashlib,json,math,os,signal,struct,subprocess,sys,time
from native_mode4_activation_proof import HoldProof,require,POSITION_BIN


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):
    with Path(path).open('x')as f:json.dump(value,f,indent=2);f.write('\n')
def emit(kind,**data):
    try:print(json.dumps(dict(type=kind,at=time.monotonic(),**data)),flush=True)
    except BrokenPipeError:pass


class Observation:
    def __init__(self,c,role):
        import rclpy
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from can_bus.msg import Frame,Status
        from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,BilateralState
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.rclpy=rclpy;self.Request=MotorRequest;self.convert=message_to_ordereddict
        self.c=c;self.role=role;self.p=HoldProof();self.rows=[];self.states={};self.replies=[]
        self.status=None;self.legacy=None;self.sequence=0;self.controls=[];self.closed=False
        self.source=c['source']if role=='parent'else c['source']+'_stop'
        self.subs=[];self.stops=0
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('native_mode4_'+role+'_'+str(os.getpid()),enable_rosout=False,start_parameter_services=False)
        q=lambda depth,reliable:QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        for kind,topic in [('TX','tx_observed'),('RX','rx')]:
            self.subscribe(Frame,c['bus']+'/'+topic,q(8192,False),lambda v,k=kind:self.frame(k,v))
        for axis in(1,2,3):
            ns=c['axes'][str(axis)]
            self.subscribe(MotorState,ns+'/state',q(4,False),lambda v,a=axis:self.state(a,v))
            self.subscribe(MotorReply,ns+'/control_result',q(256,False),lambda v,a=axis:self.reply(a,v))
        self.subscribe(Status,c['bus']+'/status',QoSProfile(depth=4,reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL),self.bus)
        self.subscribe(BilateralState,c['legacy'],q(4,False),self.old)
        self.pubs={a:self.node.create_publisher(MotorRequest,c['axes'][str(a)]+'/control',q(32,True))for a in(1,2,3)}

    def subscribe(self,typ,topic,q,callback):
        sub=self.node.create_subscription(typ,topic,callback,q);self.subs.append((sub,callback))

    def record(self,kind,value):
        require(len(self.rows)<150000,'Record capacity exceeded')
        row=dict(kind=kind,at=time.monotonic(),value=value);self.rows.append(row);return row

    def frame(self,kind,v):
        now=time.monotonic()
        self.record(kind,dict(id=v.can_id,ns=v.received_steady,data=list(v.data),length=v.length,
            channel=v.channel,fd=v.fd,brs=v.brs,extended=v.extended,rtr=v.rtr,error=v.error))
        require(v.length==8 and not v.channel and not any((v.fd,v.brs,v.extended,v.rtr,v.error)),'Unexpected CAN frame metadata')
        self.p.frame(kind,v.can_id,v.data,v.received_steady,now)

    def state(self,axis,v):
        # State timing/coordinate checks supplement the independently decoded raw CAN.
        fields=('motor_id','phase','status','mode','ready','simulated','feedback_fresh','feedback_receive_time',
            'feedback_count','absolute_position','absolute_position_valid','velocity','torque','host_fault','device_fault',
            'output_inhibited','target_active','task_active','active_source','lease_remaining','direction','software_offset','error')
        d={k:getattr(v,k)for k in fields};d['stamp_ns']=v.header.stamp.sec*10**9+v.header.stamp.nanosec
        d['ros_now_ns']=self.node.get_clock().now().nanoseconds
        self.states[axis]=self.record('state'+str(axis),d)
        require(d['motor_id']==axis and d['simulated']==self.c['private'],'State motor/backend identity changed')
        require(all(math.isfinite(d[k])for k in('absolute_position','velocity','torque','feedback_receive_time')),'Nonfinite state')
        if self.p.watching:
            require(d['ready']and d['feedback_fresh']and d['absolute_position_valid'],'State not fresh/ready')
            self.p.check_state_flags(axis,d,time.monotonic())
            require(d['direction']==1 and d['software_offset']==0,'Native coordinate mapping changed')
            require(0<=time.monotonic()-d['feedback_receive_time']<.020,'State RX older than20ms')
            require(0<=(d['ros_now_ns']-d['stamp_ns'])*1e-9<.020,'State publication older than20ms')
            require(not d['task_active'],'Unexpected task')
            if axis!=3:require(d['mode']==1 and d['phase']==d['status']==0 and not d['active_source'],'A/B active or remapped')
            else:
                require(d['mode']in(1,4),'Unexpected C mode')
                if d['status']==1:require(d['active_source']==self.c['source'],'Unexpected C active source')

    def reply(self,axis,v):
        if v.client_id==self.source:
            self.replies.append(self.record('reply'+str(axis),self.convert(v)))

    def bus(self,v):
        fields=('epoch','backend','ready','endpoint_ready','clients','client_names','client_tokens','client_quiet',
            'client_faults','client_rx_ready','heartbeat_sequences','maintenance_owner','all_quiet','observer_dropped',
            'error','client_errors','group_faults')
        converted=self.convert(v);d={k:converted[k]for k in fields};self.status=self.record('bus',d)
        require(d['epoch']==self.c['epoch']and d['backend']==('sim'if self.c['private']else'serial'),'Broker identity changed')
        require(d['clients']==3 and d['ready']and d['endpoint_ready'],'Broker not ready')
        require(not any(d[k]for k in('error','client_errors','group_faults','observer_dropped')),'Broker error/drop')
        require(not any(d['client_faults'])and all(d['client_rx_ready']),'Broker client fault/not receiving')
        if not self.c['private']:
            require(dict(zip(d['client_names'],d['client_tokens']))==self.c['tokens'],'Broker clients changed')

    def old(self,v):
        d=dict(phase=v.phase,controller_source=v.controller_source,command_count=v.command_count,
               stop_confirmed=v.stop_confirmed)
        self.legacy=self.record('legacy',d)
        require(d['phase']==0 and d['controller_source']=='bilateral_b38c17e24969a0fc'and d['command_count']==10637,
                'Legacy bilateral controller changed')

    def pump(self):
        for sub,callback in self.subs:
            for _ in range(128):
                with sub.handle:sample=sub.handle.take_message(sub.msg_type,sub.raw)
                if sample is None:break
                try:callback(sample[0])
                except BaseException as e:self.p.fail(repr(e))
        now=time.monotonic()
        try:
            self.p.tick(now)
            if self.p.watching:
                require(self.status is not None and 0<=now-self.status['at']<.1,'Broker status stale')
                require(self.legacy is not None and 0<=now-self.legacy['at']<.1,'Legacy state stale')
                require(len(self.states)==3 and all(0<=now-v['at']<.020 for v in self.states.values()),'Motor State stale')
        except BaseException as e:self.p.fail(repr(e))

    def ready(self,mode=None):
        now=time.monotonic()
        return (self.p.failure is None and self.p.fresh_off(now)and len(self.states)==3
            and all(v['value']['phase']==v['value']['status']==0 and 0<=now-v['at']<.020 for v in self.states.values())
            and(mode is None or self.states[3]['value']['mode']==mode)
            and self.status is not None and now-self.status['at']<.1 and self.status['value']['all_quiet']
            and not self.status['value']['maintenance_owner']and self.legacy is not None and now-self.legacy['at']<.1
            and all(p.get_subscription_count()>0 for p in self.pubs.values()))

    def send(self,axis,kind,operation=0,**values):
        if self.role=='monitor':require(kind==2 and operation==2 and not values,'Monitor is STOP-only')
        else:
            allowed=(kind in(1,4,5)or(kind==3 and values.get('write',False)is False)
                     or(kind==2 and operation in(1,2,4)))
            require(allowed and(axis==3 or(kind==2 and operation==2)),'Parent command outside bounded diagnostic')
            if kind==2 and operation==1:
                require(not any(v['kind']==2 and v['operation']==1 for v in self.controls),'Repeated ENABLE')
            if kind==2 and operation==4:require(values.get('mode')in(1,4),'Unsupported mode')
        self.sequence+=1
        msg=self.Request(client_id=self.source,request_id=self.sequence,valid_for=.1,kind=kind,operation=operation,**values)
        msg.header.stamp=self.node.get_clock().now().to_msg()
        d=dict(axis=axis,kind=kind,operation=operation,request=self.convert(msg),at=time.monotonic())
        self.controls.append(d);self.record('request',d);self.pubs[axis].publish(msg)
        return self.sequence

    def stop(self):
        self.stops+=1
        for a in(1,2,3):self.send(a,2,2)

    def close(self,out,extra):
        self.closed=True
        self.node.destroy_node();self.rclpy.shutdown()
        with gzip.open(out/'records.jsonl.gz','xt',compresslevel=1)as f:
            for row in self.rows:f.write(json.dumps(row,separators=(',',':'))+'\n')
        write(out/'RESULT.json',dict(proof=self.p.summary(),controls=self.controls,rows=len(self.rows),**extra))


def monitor(c,out):
    out.mkdir();o=Observation(c,'monitor');boot=time.monotonic();last_ping=boot;pending=b''
    ready=False;done=False;finish=False;stopped=False;signal_seen=[];off_start=None;failed_at=None
    os.set_blocking(0,False)
    for sig in(signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda s,f:signal_seen.append(s))
    try:
        while time.monotonic()-boot<40.:
            o.pump();now=time.monotonic()
            try:data=os.read(0,4096)
            except BlockingIOError:data=None
            if data==b'' and not finish:o.p.fail('Parent pipe EOF')
            if data:pending+=data
            while b'\n'in pending:
                line,pending=pending.split(b'\n',1)
                try:
                    cmd=json.loads(line);kind=cmd['type']
                    if kind=='PING':last_ping=now
                    elif kind=='ARM':
                        require(ready and o.ready(4),'Monitor not ready in mode4')
                        own=o.states[3]['value']['absolute_position'];require(abs(cmd['anchor']-own)<=2*POSITION_BIN,'ARM anchor disagrees with independent State')
                        o.p.arm(time.monotonic(),own);emit('ARMED',anchor=own)
                    elif kind=='FINISH':
                        require(done and o.p.fresh_off(now),'FINISH before independent off tail')
                        finish=True
                    else:raise RuntimeError('Unknown parent message')
                except BaseException as e:o.p.fail(repr(e))
            if signal_seen:o.p.fail('Monitor signal '+str(signal_seen[0]))
            if not ready:
                if o.ready():ready=True;o.p.watching=True;emit('READY')
                elif now-boot>8.:o.p.fail('Monitor readiness timeout')
            if ready and not finish and now-last_ping>.2:o.p.fail('Parent heartbeat200ms expired')
            if o.p.failure and not stopped:
                failed_at=now;o.stop();stopped=True;emit('STOP_REQUESTED',reason=o.p.failure)
            # Failure remains recorded; raw fresh disabled closure can still complete.
            need_tail=o.p.coff is not None or stopped
            if need_tail and o.p.tail_after_ns is None:o.p.begin_tail(now)
            if need_tail and o.p.tail_span(now)>=5. and not done:
                done=True;emit('OFF_TAIL',duration=o.p.tail_span(now),failure=o.p.failure)
            if stopped and failed_at is not None and now-failed_at>.1 and o.stops<3 and not o.p.fresh_off(now):o.stop()
            if done and(finish or o.p.failure):break
            time.sleep(.0002)
        require(done,'Independent five-second disabled tail missing')
    except BaseException as e:
        o.p.fail(repr(e))
        if not stopped:o.stop();stopped=True
    finally:
        o.close(out,dict(role='monitor',done=done,stopped=stopped,finished=finish,private=c['private'],signals=signal_seen))
    emit('DONE',passed=o.p.failure is None,done=done)
    return 0 if done and not o.p.failure else 1


class MonitorChild:
    def __init__(self,config,output):
        self.log=(output/'monitor.stdout').open('xb');self.err=(output/'monitor.stderr').open('xb')
        self.p=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--config',str(config),'--role','monitor'],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.err,start_new_session=True,bufsize=0)
        os.set_blocking(self.p.stdout.fileno(),False);os.set_blocking(self.p.stdin.fileno(),False)
        self.rows=[];self.pending=b'';self.last_ping=0.
        stat=Path('/proc',str(self.p.pid),'stat').read_text().rsplit(')',1)[1].split()
        write(output/'monitor.spawned.json',dict(pid=self.p.pid,start_ticks=stat[19],command=[sys.executable,str(Path(__file__).resolve()),'--config',str(config),'--role','monitor']))
    def send(self,kind,**value):
        data=(json.dumps(dict(type=kind,**value))+'\n').encode()
        require(os.write(self.p.stdin.fileno(),data)==len(data),'Partial monitor pipe write')
    def pump(self):
        now=time.monotonic()
        if self.p.poll()is None and now-self.last_ping>=.02:self.send('PING');self.last_ping=now
        for _ in range(8):
            try:data=os.read(self.p.stdout.fileno(),65536)
            except BlockingIOError:break
            if not data:break
            self.log.write(data);self.pending+=data
        while b'\n'in self.pending:
            line,self.pending=self.pending.split(b'\n',1)
            try:self.rows.append(json.loads(line))
            except ValueError:self.rows.append(dict(type='NON_JSON',text=line.decode(errors='replace')))
    def has(self,kind):return any(r.get('type')==kind for r in self.rows)
    def close(self,out):
        require(self.p.poll()is not None,'Monitor still live; do not terminate independent guard before disabled closure')
        self.p.wait();self.pump();self.p.stdin.close();self.p.stdout.close();self.log.close();self.err.close()
        write(out/'monitor.terminal.json',dict(pid=self.p.pid,returncode=self.p.returncode,rows=self.rows,process_absent=not Path('/proc',str(self.p.pid)).exists()))


def parent(c,config,out):
    out.mkdir();o=None;guard=None;failure=None;restored=False;mode_attempted=False;enabled_attempted=False
    token='';events=[];signal_seen=[];gc.disable()
    for sig in(signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda s,f:signal_seen.append(s))
    def event(name,**values):events.append(dict(name=name,at=time.monotonic(),**values))
    def pump(check=True):
        o.pump()
        if guard:guard.pump()
        if signal_seen:o.p.fail('Parent signal '+str(signal_seen[0]))
        if check:
            require(o.p.failure is None,o.p.failure)
            if guard:require(not guard.has('STOP_REQUESTED'),'Independent monitor requested STOP')
    def wait(pred,seconds,check=True):
        end=time.monotonic()+seconds
        while True:
            pump(check)
            if pred():return
            require(time.monotonic()<end,'Bounded parent wait expired')
            time.sleep(.0002)
    def call(kind,operation=0,check=True,**values):
        seq=o.send(3,kind,operation,**values)
        wait(lambda:any(v['value']['request_id']==seq and v['value']['kind']==kind for v in o.replies),.5,check)
        replies=[v['value']for v in o.replies if v['value']['request_id']==seq and v['value']['kind']==kind]
        require(all(r==replies[0]for r in replies),'Conflicting operation replies')
        require(replies[0]['success'],replies[0]['message']);return replies[0]
    def operation_done(op,check=True):
        end=time.monotonic()+2.
        while True:
            r=call(5,operation_id=op,check=check)
            if r['state']==1:return r
            require(r['state']==0 and time.monotonic()<end,'Register operation failed/deadline')
            time.sleep(.002)
    def setmode(value,check=True):
        mark=time.monotonic_ns();r=call(2,4,mode=value,check=check);result=operation_done(r['operation_id'],check)
        require(result['address']==10 and result['raw_value']==value,'Mode confirmation mismatch')
        wait(lambda:o.p.fresh_off(time.monotonic())and o.states[3]['value']['mode']==value,2.,check)
        event('mode_confirmed',mode=value,mark_ns=mark,operation=result)
    def readregs(check=True):
        start=time.monotonic_ns();r=call(3,addresses=[9,10,32,80],check=check)
        require(len(r['operation_ids'])==4,'Read batch size changed')
        values={}
        for rid,op in zip((9,10,32,80),r['operation_ids']):
            item=operation_done(op,check);require(item['address']==rid,'Read address mismatch');values[str(rid)]=item
        require(values['9']['raw_value']==2000 and struct.unpack('<f',struct.pack('<I',values['32']['raw_value']))[0]==40.,'C watchdog/bandwidth changed')
        event('readback',start_ns=start,values=values);return values
    try:
        o=Observation(c,'parent');wait(lambda:o.ready(1),8.)
        # Discovery settling is read-only; failures do not permit ENABLE retries.
        settle=time.monotonic()+2.
        wait(lambda:time.monotonic()>=settle,2.5)
        call(4);o.p.watching=True
        guard=MonitorChild(config,out);wait(lambda:guard.has('READY'),10.)
        require(guard.p.poll()is None,'Monitor exited before mode preparation')
        mode_attempted=True;setmode(4);registers=readregs();require(registers['10']['raw_value']==4,'C not mode4')
        wait(lambda:o.ready(4),2.)
        token=call(1,1,owner=c['source'],duration=1.)['token'];require(bool(token),'No activation lease')
        anchor=o.states[3]['value']['absolute_position'];o.p.arm(time.monotonic(),anchor)
        guard.send('ARM',anchor=anchor);wait(lambda:guard.has('ARMED'),.1)
        require(guard.p.poll()is None,'Monitor lost before ENABLE')
        enabled_attempted=True;event('single_enable_intent',anchor=anchor)
        call(2,1,token=token)
        wait(lambda:o.p.coff is not None,.3)
        require(o.p.enable_count==1 and o.p.seen_enabled and o.p.targets_before>=1 and o.p.targets_after>=1,
                'Activation physical proof incomplete')
        require(o.p.fc is not None and o.p.fd is not None and .08<=(o.p.fd-o.p.fc)*1e-9<=.17,
                'Unexpected activation/command-timeout duration')
        event('natural_expiry_confirmed',proof=o.p.summary())
        # Explicit STOP clears transient expiry explanations; no neutral target is sent.
        o.stop();call(1,3,token=token);token=''
        wait(lambda:guard.has('OFF_TAIL'),6.)
        setmode(1);registers=readregs();require(registers['10']['raw_value']==1,'C mode1 restoration missing')
        restored=True;wait(lambda:o.ready(1),2.)
        guard.send('FINISH');wait(lambda:guard.p.poll()is not None,2.)
        require(guard.p.returncode==0,'Independent monitor did not pass')
        guard.close(out);event('complete')
    except BaseException as e:
        failure=repr(e);event('failure',error=failure)
        if o:
            o.p.fail(failure);o.stop()
            try:
                wait(lambda:o.p.fresh_off(time.monotonic()),2.,False)
                if token:
                    try:call(1,3,token=token,check=False);token=''
                    except BaseException as x:event('lease_cleanup_error',error=repr(x))
                # Restore only after confirmed disabled/near-stationary feedback.
                if mode_attempted and o.states[3]['value']['phase']==0:
                    if o.states[3]['value']['mode']==4:setmode(1,False)
                    registers=readregs(False);restored=registers['10']['raw_value']==1
                if guard and guard.p.poll()is None:
                    # Closing the pipe engages the independent STOP and five-second tail.
                    guard.p.stdin.close();guard.last_ping=float('inf')
                    wait(lambda:guard.p.poll()is not None,8.,False)
                if guard and guard.p.poll()is not None:
                    if guard.p.stdin.closed:
                        guard.p.wait();guard.pump();guard.p.stdout.close();guard.log.close();guard.err.close()
                        write(out/'monitor.terminal.json',dict(pid=guard.p.pid,returncode=guard.p.returncode,rows=guard.rows,
                            process_absent=not Path('/proc',str(guard.p.pid)).exists()))
                    else:guard.close(out)
            except BaseException as x:event('cleanup_error',error=repr(x))
    finally:
        if o:o.close(out,dict(role='parent',passed=failure is None,root_failure=failure,events=events,
            restored_mode1=restored,mode_attempted=mode_attempted,enabled_attempted=enabled_attempted,
            private=c['private'],monitor_live=guard is not None and guard.p.poll()is None))
        gc.enable()
    emit('RESULT',passed=failure is None,restored_mode1=restored,error=failure)
    return 0 if failure is None else 1


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--role',choices=('parent','monitor'),required=True)
    args=ap.parse_args();c=json.loads(args.config.read_text())
    require(os.environ.get('ROS_DOMAIN_ID')==str(c['domain'])and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Wrong DDS environment')
    expected=json.loads(Path(c['environment']['path']).read_text())
    require(sha(c['environment']['path'])==c['environment']['sha256']and dict(os.environ)==expected,'Environment changed')
    for ref in c['pins']:require(sha(ref['path'])==ref['sha256'],'Pinned source/config changed: '+ref['path'])
    require(sha(__file__)==c['runner_sha256'],'Runner changed')
    if c['private']:require(c['domain']==209 and not c['hardware_admission'],'Private fixture cannot admit hardware')
    else:
        require(c['domain']==0 and c['hardware_admission'],'Hardware admission absent')
        evidence=json.loads(Path(c['private_validation']['path']).read_text())
        require(sha(c['private_validation']['path'])==c['private_validation']['sha256']and evidence['passed'],'Private validation missing')
        require(evidence['runner_sha256']==sha(__file__),'Private validation refers to another runner')
        sys.path[:0]=[c['support_directory'],str(Path(c['support_directory'])/'resume-20261118-contact')]
        import root_session392_ABC_native_observer_support as z
        require(z.D['native_mode4_installed']and z.D['epoch']==c['epoch'],'Wrong actual deployment')
        # Monitor is started while mode1 is disabled. Parent independently rechecks before any operation.
        z.fresh()
    out=Path(c['output']);gc.disable()
    return monitor(c,out/'monitor')if args.role=='monitor'else parent(c,args.config,out)


if __name__=='__main__':raise SystemExit(main())
