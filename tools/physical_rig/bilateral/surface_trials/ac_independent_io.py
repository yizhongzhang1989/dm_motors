"""ROS/pipe adapter for the independent AC proofs; no entry point or auto-start.

Only a separately reviewed parent may construct this adapter on the hardware
DDS domain. The monitor role exposes DISABLE only. Construction is read-only.
"""
import copy
import gc
import hashlib
import importlib.util
import json
import os
import resource
from pathlib import Path
import signal
import subprocess
import time
from ac_independent_proof import ACProof, require
from trial_contract import LEGACY_FIELDS
from c26_base import STATE_FIELDS as C_STATE_FIELDS

STATE_FIELDS = tuple(dict.fromkeys(C_STATE_FIELDS+('ready','host_fault','device_fault','control_owner',
    'task_active','absolute_position_valid','feedback_count','mos_temperature','rotor_temperature')))
FEEDBACK_FIELDS = ('motor_id','feedback_count','receive_time','position','native_position','absolute_position',
    'absolute_position_valid','velocity','torque','mos_temperature','rotor_temperature','target_active','applied_target_sequence')
BUS_FIELDS = ('epoch','ready','endpoint_ready','maintenance_owner','group_faults','client_faults',
              'observer_dropped','client_names','client_tokens')
TARGET_REPLY_FIELDS = ('client_id','request_id','target_sequence','kind','success','message')


def source_row(msg, method, convert):
    # Target acknowledgments are1000Hz. Configuration/capability/task payloads
    # belong to other message kinds; projecting the fields actually consumed by
    # the proofs avoids recursively copying their empty nested payloads here.
    # The independent recorder still retains every complete ROS message.
    if method == 'reply' and msg.kind == 11:
        return {key:getattr(msg,key) for key in TARGET_REPLY_FIELDS}
    return convert(msg)


def checked_file(ref):
    p=Path(ref['path']);require(p.is_absolute() and p.is_file()
        and hashlib.sha256(p.read_bytes()).hexdigest()==ref['sha256'],'Bound file changed: '+str(p))
    return p


class Child:
    """Nonblocking pipes; retain non-JSON output and reap without parsing exceptions."""
    def __init__(self, command, folder, name):
        self.name=name;self.rows=[];self.pending=b'';self.eof=False;self.seq=0
        self.raw=(Path(folder)/(name+'.stdout.raw')).open('xb')
        self.err=(Path(folder)/(name+'.stderr.log')).open('xb')
        self.process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.err,
                                      bufsize=0,start_new_session=True)
        os.set_blocking(self.process.stdout.fileno(),False)
        os.set_blocking(self.process.stdin.fileno(),False)

    def send(self, value):
        data=value.encode();written=os.write(self.process.stdin.fileno(),data)
        require(written==len(data),'Child command partial write: '+self.name)

    def drain(self):
        result=[];start=time.monotonic()
        for _ in range(8):
            if time.monotonic()-start>.0005:break
            try:data=os.read(self.process.stdout.fileno(),65536)
            except BlockingIOError:break
            if not data:self.eof=True;break
            self.raw.write(data);self.pending+=data
        while b'\n'in self.pending:
            line,self.pending=self.pending.split(b'\n',1)
            try:value=json.loads(line)
            except (ValueError,UnicodeDecodeError):value=dict(type='NON_JSON',text=line.decode(errors='replace'))
            row=dict(received=time.monotonic(),value=value);self.rows.append(row);result.append(row)
        return result

    def milestone(self, kind):
        rows=[r['value']for r in self.rows if r['value'].get('type')==kind]
        require(len(rows)<=1,'Repeated child milestone: '+kind)
        return rows[0]if rows else None

    def reap(self, pump, timeout=1.):
        # Physical stopping precedes this method. Pump remains live while waiting.
        sent=[]
        for sig,span in [(None,timeout),(signal.SIGTERM,.5),(signal.SIGKILL,.5)]:
            if self.process.poll() is not None:break
            if sig is not None:self.process.send_signal(sig);sent.append(int(sig))
            end=time.monotonic()+span
            while self.process.poll() is None and time.monotonic()<end:
                pump();self.drain()
        require(self.process.poll() is not None,'Child still live after bounded reaping')
        self.process.wait();self.drain()
        self.process.stdin.close();self.process.stdout.close();self.raw.close();self.err.close()
        return dict(pid=self.process.pid,returncode=self.process.returncode,signals=sent,eof=self.eof,
                    partial_stdout=self.pending.decode(errors='replace'),rows=copy.deepcopy(self.rows))


class Observer:
    def __init__(self, config, role, capture_directory=None):
        require(role in ('parent','monitor'),'Unknown observer role')
        self.c,self.role=copy.deepcopy(config),role
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorSetpoint,MotorRequest,MotorReply,MotorPositionObservation,BilateralState
        from can_bus.msg import Status
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.rclpy,self.convert,self.Request=rclpy,message_to_ordereddict,MotorRequest
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.nodes={};self.executors={};self.counts={k:0 for k in ('main','source','native')}
        self.subscription_groups={k:[] for k in self.counts};self.cursors={k:0 for k in self.counts}
        self.drain_stats={k:dict(calls=0, callbacks=0, max_elapsed=0., max_callbacks=0) for k in self.counts}
        self.subs=[];self.pubs={};self.raw={};self.closed=False;self.requests=[];self.capabilities={}
        self.raw_acquired = {}
        self.idle_waits = 0
        self.idle_wait_max = 0.
        self.cpu_started = time.process_time()
        self.wall_started = time.monotonic()
        self.proof=ACProof(config,time.monotonic());self.sequence=10**9
        # These processes have a finite lifetime and retain their evidence until
        # stopping. A full cyclic-GC scan of the growing evidence heap can pause
        # every input stream together. Refcount disposal stays enabled; defer
        # cyclic collection until all raw readers and ROS executors are closed.
        self.gc_was_enabled=gc.isenabled();gc.disable()
        quality=lambda depth,reliable:QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        try:
            if capture_directory is not None:
                capture_directory=Path(capture_directory)
                require(capture_directory.is_absolute(),'Capture directory must be absolute')
                capture_directory.mkdir()
            for k in self.counts:
                n=Node('ac_'+role+'_'+k+'_'+str(os.getpid()),start_parameter_services=False,enable_rosout=False)
                self.nodes[k]=n
            def subscribe(k,typ,topic,method,axis=None,fields=None,reliable=True,depth=4096):
                def callback(msg):
                    # Capture paired source/steady clocks before conversion.
                    # Subtracting a post-conversion ROS age from a pre-conversion
                    # steady time falsely dates publication before it occurred.
                    source_now_ns=n.get_clock().now().nanoseconds if method in ('target','control','reply') else None
                    now=time.monotonic();self.counts[k]+=1
                    try:
                        if fields is None:row=source_row(msg,method,message_to_ordereddict)
                        else:
                            row={f:getattr(msg,f)for f in fields}
                            if 'active_target'in row:row['active_target']=message_to_ordereddict(msg.active_target)
                        if method in ('target','control','reply'):
                            row['source_stamp_ns']=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                            row['source_now_ns']=source_now_ns
                        if method=='reply'and row['kind']==4:
                            self.capabilities[(axis,row['request_id'])]=dict(row=copy.deepcopy(row),observed=now)
                        args=(row,now)if axis is None else(axis,row,now)
                        self.proof.dispatch(method,*args)
                    except Exception as error:self.proof.fail(f'{method} callback: {error!r}',time.monotonic())
                n=self.nodes[k]
                sub=n.create_subscription(typ,topic,callback,quality(depth,reliable))
                self.subs.append((n,sub));self.subscription_groups[k].append((sub,callback))
            for a in (1,2,3):
                subscribe('main',MotorState,f'/motor_{a}/state','state',a,STATE_FIELDS,False,1)
                subscribe('main',MotorFeedback,f'/motor_{a}/feedback','feedback',a,FEEDBACK_FIELDS,False)
                subscribe('source',MotorSetpoint,f'/motor_{a}/target','target',a)
                subscribe('source',MotorRequest,f'/motor_{a}/control','control',a)
                # Replies must arrive within the existing proof deadlines. A
                # reliable reader can withhold fresh replies behind old history.
                # Missing critical replies still fail the application proof.
                subscribe('source',MotorReply,f'/motor_{a}/control_result','reply',a,reliable=False)
                self.pubs[a]=self.nodes['source'].create_publisher(MotorRequest,f'/motor_{a}/control',quality(64,True))
            for a in (1,3):subscribe('native',MotorPositionObservation,f'/motor_{a}/position_observation','native',a,None,False)
            subscribe('main',BilateralState,'/bilateral_control/state','legacy_state',None,LEGACY_FIELDS,False,1)
            subscribe('main',Status,'/can/main/status','bus_status',None,BUS_FIELDS,False,1)
            spec=importlib.util.spec_from_file_location('ac_raw_reader',checked_file(config['raw_reader']))
            mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
            for k in ('rx','tx'):
                ref=config['raw_'+k];checked_file(ref)
                self.raw[k]=mod.RawRxPipe(ref['path'],ref['sha256'],
                    record_path=capture_directory/(k+'.bin') if capture_directory is not None else None)
        except BaseException:
            self.close();raise

    def pump(self, strict=True):
        before = sum(self.counts.values()) + sum(r.sequence for r in self.raw.values())
        all_empty = True
        try:
            for k in ('rx','tx'):
                def receive_raw(row, now, k=k):
                    self.raw_acquired[k] = row['received_steady']*1e-9
                    self.proof.dispatch(k, row, now)
                self.raw[k].drain(receive_raw,max_frames=96,budget=.0006)
            for k in ('source','main','native'):
                start=time.monotonic()
                # Direct nonblocking takes use the same rclpy handle API as
                # Executor._take_subscription. These nodes have no timers or
                # clients to execute. Round-robin reads avoid executor ready-list
                # exhaustion masquerading as an empty DDS queue, while keeping
                # every message and the same acquisition-based20ms checks.
                steps = 64 if k in ('main','source') else 6
                budget = .002 if k in ('main','source') else .0006
                first_count = self.counts[k]
                idle=0;group=self.subscription_groups[k]
                for _ in range(steps):
                    sub,callback=group[self.cursors[k]]
                    self.cursors[k]=(self.cursors[k]+1)%len(group)
                    with sub.handle:msg_info=sub.handle.take_message(sub.msg_type,sub.raw)
                    if msg_info is None:idle+=1
                    else:idle=0;callback(msg_info[0])
                    if idle>=len(group) or time.monotonic()-start>budget:break
                stats = self.drain_stats[k]
                callbacks = self.counts[k]-first_count
                stats['calls'] += 1; stats['callbacks'] += callbacks
                stats['max_elapsed'] = max(stats['max_elapsed'], time.monotonic()-start)
                stats['max_callbacks'] = max(stats['max_callbacks'], callbacks)
                # Hitting the take/time budget is not evidence of an empty
                # queue. Back off only after every subscription was checked.
                all_empty = all_empty and idle >= len(group)
            now=time.monotonic()
            self.proof.dispatch('tick',now)
            if self.proof.armed is not None:
                require(self.io_ready(now), 'Own raw IPC/acquisition20ms stale')
        except Exception as error:self.proof.fail('Adapter pump: '+repr(error),time.monotonic())
        if strict:require(self.proof.failure is None,self.proof.failure)
        after = sum(self.counts.values()) + sum(r.sequence for r in self.raw.values())
        c_end = self.proof.c26.plan_end
        critical_stop = (c_end is not None and time.monotonic() >= c_end-.020
                         and self.proof.c26.fd_wire is None)
        if (all_empty and before == after and self.proof.failure is None
                and not critical_stop
                and not any(r.pending for r in self.raw.values())):
            # Idle spinning occupied a whole CPU core in each observer. This
            # bounded requested wait applies only after a fully empty pass;
            # all acquisition deadlines and emergency paths remain unchanged.
            started = time.monotonic()
            time.sleep(.0003)
            self.idle_waits += 1
            self.idle_wait_max = max(self.idle_wait_max, time.monotonic()-started)

    def io_ready(self, now):
        return (set(self.raw)=={'rx','tx'} and all(r.p.poll() is None and r.latest is not None
                and 0<=now-r.latest<.020 and k in self.raw_acquired
                and 0<=now-self.raw_acquired[k]<.020 for k,r in self.raw.items()))

    def operation(self, axis, operation, safety=False):
        require(operation in (1,2) and (self.role=='parent'or operation==2),'Monitor can only DISABLE')
        require(operation!=1 or axis in (1,3)and not safety,'No B ENABLE')
        if safety:
            source=self.c['stop_sources'][0 if self.role=='parent'else 1]
        else:
            require(self.role=='parent'and axis in (1,3),'Only parent owns normal A/C operations')
            source=self.c['a_source']if axis==1 else self.c['c_source']
        self.sequence+=1
        req=self.Request(client_id=source,request_id=self.sequence,valid_for=.3,kind=2,operation=operation)
        req.header.stamp=self.nodes['source'].get_clock().now().to_msg()
        sent=time.monotonic();self.pubs[axis].publish(req)
        row=dict(axis=axis,operation=operation,source=source,request_id=self.sequence,sent=sent,returned=time.monotonic())
        self.requests.append(row);return row

    def request_capabilities(self, axis):
        require(self.role == 'parent' and self.proof.armed is None,
                'Capabilities are read only before ARM by the parent')
        source = self.proof.capabilities.sources[axis]
        self.sequence += 1
        req = self.Request(client_id=source, request_id=self.sequence, valid_for=.3, kind=4)
        req.header.stamp = self.nodes['source'].get_clock().now().to_msg()
        sent = time.monotonic(); self.pubs[axis].publish(req)
        row = dict(axis=axis, kind=4, source=source, request_id=self.sequence,
                   sent=sent, returned=time.monotonic())
        self.requests.append(row)
        return row

    def emergency_stop(self, reason):
        self.proof.abort(time.monotonic(),reason)
        # Attempt every axis even if one publisher raises. Caller continues
        # observing off feedback; publication or this return is not proof.
        errors=[]
        for a in (1,2,3):
            try:self.operation(a,2,safety=True)
            except Exception as error:errors.append(dict(axis=a,error=repr(error)))
        return errors

    def close(self):
        if self.closed:return
        self.closed=True;errors=[];raw={}
        closing_capture=None
        cutoff=self.proof.off.tail_finished
        if cutoff is not None and self.proof.off.failure is None and self.proof.off.all_matched():
            try:
                from ac_raw_capture import drain_closed_tail
                closing_capture=drain_closed_tail(self.raw,cutoff)
            except Exception as error:errors.append('Closing raw capture: '+repr(error))
        for k,r in self.raw.items():
            try:raw[k]=r.close()
            except Exception as error:errors.append(repr(error))
        for k,e in self.executors.items():
            try:e.remove_node(self.nodes[k]);require(e.shutdown(timeout_sec=0.),'Executor still active')
            except Exception as error:errors.append(repr(error))
        for n in self.nodes.values():
            try:n.destroy_node()
            except Exception as error:errors.append(repr(error))
        try:
            if self.rclpy.ok():self.rclpy.shutdown()
        except Exception as error:errors.append(repr(error))
        self.closure=dict(raw=raw,errors=errors,closing_capture=closing_capture,drain_stats=self.drain_stats,raw_acquired=self.raw_acquired,
                          gc_deferred=True,max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                          idle_waits=self.idle_waits,idle_wait_max=self.idle_wait_max,
                          cpu_seconds=time.process_time()-self.cpu_started,
                          elapsed_seconds=time.monotonic()-self.wall_started)
        if self.gc_was_enabled:gc.enable()
        return self.closure
