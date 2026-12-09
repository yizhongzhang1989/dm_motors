"""One C5mrad MOVE and an independent STOP-only monitor.

The current driver generates the finite quintic motion. Hardware use requires
exact bindings, source pins and private actual-node/supervisor verification.
"""
from pathlib import Path
import argparse,gc,gzip,hashlib,json,math,os,signal,struct,subprocess,sys,time
from native_mode4_move_proof import MoveProof,require,POSITION_BIN


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):
    with Path(path).open('x')as f:json.dump(value,f,indent=2);f.write('\n')
def emit(kind,**data):
    try:print(json.dumps(dict(type=kind,at=time.monotonic(),**data)),flush=True)
    except BrokenPipeError:pass


def verify_witnessed_driver(evidence,driver_sha256,parameters):
    require(evidence.get('actual_witnessed_motion_passed')is True
            and evidence.get('candidate_driver_sha256')==driver_sha256
            and isinstance(driver_sha256,str)and len(driver_sha256)==64,
            'Witnessed release lacks matching actual-node driver validation')
    expected=dict(mode=1,mode4_safe_activation=True,mode4_activation_velocity_limit=.02,
                  mode4_command_velocity_limit=.04,mode4_activation_current_ratio=.06,
                  mode4_max_position_excursion=.05)
    require(all(parameters.get(k)==v for k,v in expected.items()),'Witnessed startup envelope differs')


class Observation:
    def __init__(self,c,role):
        import rclpy
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from can_bus.msg import Frame,Status
        from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,BilateralState,MotorTask,MotorTarget,MotorTaskEvent,MotorSetpoint,MotorOutputPositionObservation,MotorFeedback
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.rclpy=rclpy;self.Request=MotorRequest;self.Task=MotorTask;self.Target=MotorTarget;self.convert=message_to_ordereddict
        self.c=c;self.role=role;initial_duration=1.2 if c.get('witnessed_release')else c.get('move_duration',1.2)
        self.p=MoveProof(initial_duration);self.rows=[];self.states={};self.replies=[]
        self.disabled_read_attempted=False;self.disabled_read_at=None;self.output81_query_ns=0;self.output81_reply_ns=0
        self.Setpoint=MotorSetpoint;self.stream_pub=None
        if c.get('current_release'):
            from native_mode4_release_proof import ReleaseProof
            self.p=ReleaseProof(initial_duration)
        if c.get('joint_damping'):
            require(c.get('current_release') and c.get('integral_comparison') and c.get('move_duration',1.2)==(.85 if c.get('witnessed_release')else 1.2)
                and not c.get('velocity_comparison') and not c.get('endpoint_dwell'),'Joint profile must be original short KI=0 release')
            from native_ac_damped_release_proof import JointProof
            if c.get('witnessed_release'):
                require(c.get('a_native_damping')==3 and not c.get('moving_release'),'Witnessed release requires separate D3 profile')
                from native_witnessed_release_proof import WitnessedJointProof
                self.p=WitnessedJointProof(c['source'])
                if c.get('speed_proportional_comparison'):
                    from native_speed_gain_witness import SpeedGainWitness
                    self.p=SpeedGainWitness(c['source'])
            else:self.p=JointProof(c['source'],c.get('a_native_damping',1),c.get('moving_release',False))
            if c.get('zero_speed_probe'):
                from native_zero_speed_probe import ZeroSpeedProbe
                if c.get('activation_hold_probe'):
                    from native_activation_hold_probe import ActivationHoldProbe
                    if c.get('stream_hold_probe'):
                        from native_stream_hold_probe import StreamHoldProbe
                        if c.get('relative_position_probe'):
                            from native_relative_position_probe import RelativePositionProbe
                            if c.get('dwell_relative_position_probe'):
                                from native_dwell_relative_position_probe import DwellRelativePositionProbe
                                relative_class=DwellRelativePositionProbe
                            elif c.get('reverse_relative_position_probe'):
                                from native_reverse_relative_position_probe import ReverseRelativePositionProbe
                                relative_class=ReverseRelativePositionProbe
                            else:relative_class=RelativePositionProbe
                            self.p=relative_class(c['source'],speed_gain_raw=c.get('stationary_speed_gain_raw',0))
                        else:self.p=StreamHoldProbe(c['source'],speed_gain_raw=c.get('stationary_speed_gain_raw',0))
                    else:self.p=ActivationHoldProbe(c['source'],speed_gain_raw=c.get('stationary_speed_gain_raw',0))
                else:self.p=ZeroSpeedProbe(c['source'],speed_gain_raw=c.get('stationary_speed_gain_raw',0))
        require(c.get('joint_damping') or c.get('a_native_damping',1)==1,'A damping requires joint profile')
        require(not c.get('moving_release')or c.get('joint_damping'),'Moving release requires joint supervision')
        require(not c.get('witnessed_release')or c.get('joint_damping'),'Witnessed release requires joint supervision')
        require(not c.get('speed_proportional_comparison')or c.get('witnessed_release'),
                'Speed gain comparison requires witnessed joint release')
        if c.get('integral_comparison') and not c.get('joint_damping'):
            require(c.get('current_release'),'Integral comparison requires bounded release')
            self.p.configure_integral_comparison()
        if c.get('endpoint_dwell'):
            require(c.get('current_release')and c.get('integral_comparison'),'Endpoint dwell requires KI=0 release')
            self.p.configure_endpoint_dwell()
        if c.get('velocity_comparison'):
            require(c.get('current_release')and c.get('integral_comparison')and not c.get('endpoint_dwell'),
                    'Velocity comparison requires original short KI=0 release without extra dwell')
            self.p.configure_velocity_comparison()
        self.status=None;self.legacy=None;self.sequence=0;self.controls=[];self.closed=False
        self.pending_disabled_state=None
        self.endpoint_cache={}
        self.task_events=[]
        self.before_task_publish=None
        self.before_source_publish=None;self.source_plan=None;self.source_seen=[];self.source_retired=set()
        self.source_drop_remaining=c.get('source_canary_drop_count',0)if c['private']else 0
        self.source=c['source']if role=='parent'else c['source']+'_stop'
        self.a_pub=None;self.a_start=None;self.a_sequence=0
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
            if c.get('witnessed_release') and axis in(1,3):
                self.subscribe(MotorFeedback,ns+'/feedback',q(4096,True),lambda v,a=axis:self.native_feedback(a,v))
        self.subscribe(Status,c['bus']+'/status',QoSProfile(depth=4,reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL),self.bus)
        self.subscribe(BilateralState,c['legacy'],q(4,False),self.old)
        # Readiness includes an actual same-writer capability canary below.
        # Keep the independent50ms task delivery deadline even after that proof.
        self.subscribe(MotorRequest,c['axes']['3']+'/control',q(256,False),self.task_request)
        self.subscribe(MotorTaskEvent,c['axes']['3']+'/task_events',q(256,True),self.task_event)
        # Diagnostic only. The raw-feedback guards remain the actuation proof;
        # join these values to raw TX/RX after the bounded run has stopped.
        self.subscribe(MotorOutputPositionObservation,c['axes']['3']+'/output_position_observation',
            q(256,False),lambda v:self.record('output81',self.convert(v)))
        if c.get('post_stop_output'):
            self.subscribe(MotorOutputPositionObservation,c['axes']['3']+'/disabled_output_position_observation',
                q(512,False),lambda v:self.record('disabled_output81',self.convert(v)))
        if c.get('current_release'):
            self.subscribe(MotorSetpoint,c['axes']['3']+'/setpoint',q(256,False),self.stream_target)
            if role=='parent':self.stream_pub=self.node.create_publisher(MotorSetpoint,c['axes']['3']+'/setpoint',q(8,False))
        if c.get('joint_damping'):
            self.subscribe(MotorSetpoint,c['axes']['1']+'/setpoint',q(256,False),self.a_target)
            if role=='parent':self.a_pub=self.node.create_publisher(MotorSetpoint,c['axes']['1']+'/setpoint',q(8,False))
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
        b=list(v.data)
        if kind=='TX' and v.can_id==2047 and b==[3,0,51,81,0,0,0,0]:self.output81_query_ns=max(self.output81_query_ns,v.received_steady)
        if kind=='RX' and v.can_id==0 and b[:4]==[3,0,51,81]:self.output81_reply_ns=max(self.output81_reply_ns,v.received_steady)
        self.p.frame(kind,v.can_id,v.data,v.received_steady,now)

    def native_feedback(self,axis,v):
        d=self.convert(v);self.record('native_feedback'+str(axis),d)
        self.p.observe_native_feedback(axis,d,time.monotonic())

    def state(self,axis,v):
        # State timing/coordinate checks supplement the independently decoded raw CAN.
        fields=('motor_id','phase','status','mode','ready','simulated','feedback_fresh','feedback_receive_time',
            'feedback_count','absolute_position','absolute_position_valid','velocity','torque','host_fault','device_fault',
            'output_inhibited','target_active','task_active','active_source','lease_remaining','direction','software_offset','error','activity_available')
        d={k:getattr(v,k)for k in fields};d['stamp_ns']=v.header.stamp.sec*10**9+v.header.stamp.nanosec
        d['ros_now_ns']=self.node.get_clock().now().nanoseconds
        self.states[axis]=self.record('state'+str(axis),d)
        require(d['motor_id']==axis and d['simulated']==self.c['private'],'State motor/backend identity changed')
        require(all(math.isfinite(d[k])for k in('absolute_position','velocity','torque','feedback_receive_time')),'Nonfinite state')
        if self.p.watching:
            require(d['ready']and d['feedback_fresh']and d['absolute_position_valid'],'State not fresh/ready')
            pending_raw=self.check_state_flags(axis,d,time.monotonic())
            require(d['direction']==1 and d['software_offset']==0,'Native coordinate mapping changed')
            now=time.monotonic();age=now-d['feedback_receive_time']
            maintenance=(self.p.maintenance_allows_age(axis,now)and d['phase']==d['status']==0
                         and not d['task_active']and not d['target_active']and not d['active_source'])
            require(0<=age<(.05 if maintenance else .020),'State RX older than maintenance50ms/normal20ms')
            if age>=.020 and self.p.maintenance is not None:self.p.maintenance['strict_since']=None
            require(0<=(d['ros_now_ns']-d['stamp_ns'])*1e-9<.020,'State publication older than20ms')
            require(not d['task_active']or(axis==3 and self.p.task_id is not None),'Unexpected task')
            if axis==1 and self.c.get('joint_damping'):
                require(d['mode']==1 and not d['task_active'] and d['lease_remaining']==0,'A mode/task/lease changed')
                require(d['active_source']in('',self.c['source']) and d['phase']in(0,1,2,3) and d['status']in(0,1),'Unexpected A state/source')
                require(self.p.a.arm_at is not None or(d['phase']==d['status']==0 and not d['active_source']),'A State active before joint arm')
                if d['status']==1 and self.p.a.stop_at is None:require(d['active_source']==self.c['source'],'A damping owner lost')
            elif axis!=3:require(d['mode']==1 and d['phase']==d['status']==0 and not d['active_source'],'A/B active or remapped')
            else:
                require(d['mode']in(1,4),'Unexpected C mode')
                if d['status']==1:
                    stopping=(d['phase']==3 and self.p.fd is not None and 0<=time.monotonic()-self.p.fd*1e-9<=.05
                              and not d['target_active']and d['active_source']in('',self.c['source']))
                    stopping=stopping or(pending_raw and d['phase']==3 and not d['active_source'])
                    require(d['active_source']==self.c['source']or stopping,'Unexpected C active source')

    def check_state_flags(self,axis,d,now):
        # State and raw RX are distinct DDS topics. A disabled State may lead
        # its raw sample slightly; retain it as pending, never as raw proof.
        pending=(axis==3 and d['output_inhibited']and not d['host_fault']and not d['device_fault']
            and d['mode']==4 and self.p.valid_expiry_reason(d)and not d['target_active']and not d['task_active']
            and d['phase']==d['status']==0 and self.p.fc is not None and self.p.fd is not None and self.p.coff is None
            and 0<=now-self.p.fd*1e-9<=.05 and d['feedback_receive_time']>=self.p.fd*1e-9)
        # Actual State publication may also beat the tx_observed callback for
        # the expiry FD. Retain only this already-observed release's stopping
        # state for at most10ms. It cannot prove FD or disabled feedback.
        release=getattr(self.p,'release',None)
        pending_fd=(axis==3 and d['output_inhibited'] and not d['host_fault'] and not d['device_fault']
            and d['mode']==4 and d['error']=='Setpoint validity expired'
            and not d['target_active'] and not d['task_active'] and not d.get('active_source','')
            and d['phase']==3 and d['status']in(0,1) and self.p.fc is not None and self.p.fd is None
            and release is not None and release['last_source']is not None and release['wire_frames']>0
            and release['handover']is not None and .025<=now-release['last_source']<=.05
            and release['last_source']<=d['feedback_receive_time']<=now)
        pending_probe=(axis==3 and hasattr(self.p,'pending_stop_state') and self.p.pending_stop_state(d,now))
        if pending or pending_fd or pending_probe:
            if self.pending_disabled_state is None:
                self.pending_disabled_state=dict(state=d,at=now,deadline=now+.01,needs_off=d['phase']==0,needs_probe_terminal=pending_probe and getattr(self.p,'requires_task_terminal',True))
                self.record('disabled_state_pending_raw',self.pending_disabled_state)
            return True
        self.p.check_state_flags(axis,d,now)
        return False

    def resolve_disabled_state(self,now):
        x=self.pending_disabled_state
        if x is None:return
        require(now<=x['deadline'],'Disabled State lacks matching raw confirmation10ms')
        if (self.p.fd is not None and (not x['needs_off'] or self.p.coff is not None)
                and (not x.get('needs_probe_terminal') or self.p.probe_terminal is not None)):
            self.p.check_state_flags(3,x['state'],now)
            self.record('disabled_state_raw_joined',dict(state_at=x['at'],fd_ns=self.p.fd,raw_ns=self.p.coff,joined_at=now))
            self.pending_disabled_state=None

    def task_request(self,v):
        d=self.convert(v);self.record('observed_control',d)
        if v.kind==4 and v.client_id==self.c['source']and v.request_id in self.source_retired:
            self.record('retired_canary_arrived',dict(request_id=v.request_id));return
        if v.kind==4 and v.client_id==self.c['source']and self.source_plan is not None:
            if self.role=='monitor'and self.c.get('private')and self.c.get('source_canary_fault'):return
            if self.role=='monitor'and self.source_drop_remaining:
                self.source_drop_remaining-=1;return
            require(d==self.source_plan,'Source canary differs from the planned request')
            stamp=v.header.stamp.sec*10**9+v.header.stamp.nanosec
            age=(self.node.get_clock().now().nanoseconds-stamp)*1e-9
            if not 0<=age<=.05:
                self.record('canary_ineligible',dict(request_id=v.request_id,age=age));return
            require(self.p.armed_at is None and self.p.fresh_off(time.monotonic()),'Source canary outside disabled preparation')
            self.source_seen.append(dict(request_id=v.request_id,at=time.monotonic(),age=age))
            self.source_plan=None
            if self.role=='monitor':emit('SOURCE_SEEN',request_id=v.request_id,age=age)
        if v.kind!=7:return
        self.record('observed_task_request',d)
        now=time.monotonic();stamp=v.header.stamp.sec*10**9+v.header.stamp.nanosec
        require(0<=(self.node.get_clock().now().nanoseconds-stamp)*1e-9<=v.valid_for<=.1,'Stale MOVE request')
        self.p.accept_task(d,now,self.c['source'])
        self.p.task_seen_at=now

    def retire_canary(self,request_id):
        require(self.p.armed_at is None and self.p.fresh_off(time.monotonic()),'Canary retirement outside disabled preparation')
        planned=self.source_plan is not None and self.source_plan['request_id']==request_id
        seen=any(v['request_id']==request_id for v in self.source_seen)
        require(planned or seen,'Unknown canary retirement')
        if planned:self.source_plan=None
        self.source_seen=[v for v in self.source_seen if v['request_id']!=request_id]
        self.source_retired.add(request_id);self.record('source_canary_retired',dict(request_id=request_id))

    def task_event(self,v):
        d=self.convert(v);self.task_events.append(self.record('task_event',d))
        require(v.client_id==self.c['source']and v.task_id==self.p.task_id,'Unexpected task event identity')
        require(v.state in(1,2,3,4),'Unknown task state')
        if self.c.get('current_release'):self.p.note_task_event(d,time.monotonic())

    def stream_target(self,v):
        d=self.convert(v);self.record('observed_setpoint',d)
        if self.role=='monitor'and self.c.get('private_release_fault')=='unobserved':return
        self.p.accept_setpoint(d,time.monotonic(),self.node.get_clock().now().nanoseconds)

    def a_target(self,v):
        d=self.convert(v);self.record('observed_a_setpoint',d)
        if self.role=='monitor' and self.c.get('private_a_fault')=='unobserved':return
        self.p.a.source_message(d,time.monotonic(),self.node.get_clock().now().nanoseconds)

    def publish_a(self):
        if self.a_start is None or self.p.failure is not None or self.p.a.stop_at is not None:return
        if self.c.get('private_a_fault')=='source_loss' and self.a_sequence>=(4 if self.c.get('zero_speed_probe')else 8):return
        now=time.monotonic();due=self.a_start+self.a_sequence*.01
        if now<due:return
        require(now-due<.01 and self.a_sequence<700,'A fixed100Hz publisher deadline/capacity')
        self.a_sequence+=1
        msg=self.Setpoint(client_id=self.c['source'],token='',request_id=0,sequence=self.a_sequence,
            valid_for=.03,hold_until_lease_expiry=False,target=self.Target(**self.p.a.target))
        msg.header.stamp=self.node.get_clock().now().to_msg()
        self.record('published_a_setpoint',self.convert(msg));self.a_pub.publish(msg)

    def reply(self,axis,v):
        if self.c.get('post_stop_output') and axis==3 and v.client_id==self.c['source'] and v.kind==12:
            self.record('disabled_output_reply',self.convert(v))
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
            self.resolve_disabled_state(now)
            self.p.tick(now)
            if self.p.watching:
                require(self.status is not None and 0<=now-self.status['at']<.1,'Broker status stale')
                require(self.legacy is not None and 0<=now-self.legacy['at']<.1,'Legacy state stale')
                require(len(self.states)==3 and all(0<=now-v['at']<.020 for v in self.states.values()),'Motor State stale')
            if self.p.maintenance is not None:self.p.maintenance_strict(now,self.ready(self.p.maintenance['mode']))
        except BaseException as e:self.p.fail(repr(e))

    def ready(self,mode=None):
        now=time.monotonic()
        return (self.p.failure is None and self.pending_disabled_state is None and self.p.fresh_off(now)and len(self.states)==3
            and all(v['value']['phase']==v['value']['status']==0 and 0<=now-v['at']<.020
                    and 0<=now-v['value']['feedback_receive_time']<.020
                    and not v['value']['target_active']and not v['value']['task_active']and not v['value']['active_source']
                    for v in self.states.values())
            and(mode is None or self.states[3]['value']['mode']==mode)
            and self.status is not None and now-self.status['at']<.1 and self.status['value']['all_quiet']
            and not self.status['value']['maintenance_owner']and self.legacy is not None and now-self.legacy['at']<.1
            and all(p.get_subscription_count()>0 for p in self.pubs.values()))

    def recovery_ready(self,now):
        # A recorded failure remains a failure. Restoration additionally waits
        # for raw/state disabled feedback and the independently published broker
        # quiet state; the first status0 frame alone cannot admit maintenance.
        return (self.p.failure is not None and self.p.fresh_off(now)and len(self.states)==3
            and all(abs(v['velocity'])<=.1 for v in self.p.latest.values())
            and all(v['value']['phase']==v['value']['status']==0
                and v['value']['ready']and v['value']['feedback_fresh']and v['value']['absolute_position_valid']
                and 0<=now-v['at']<.020 and 0<=now-v['value']['feedback_receive_time']<.020
                and not any(v['value'][k]for k in('host_fault','device_fault','target_active','task_active','active_source'))
                for v in self.states.values())
            and self.status is not None and 0<=now-self.status['at']<.1
            and self.status['value']['all_quiet']and not self.status['value']['maintenance_owner']
            and self.legacy is not None and 0<=now-self.legacy['at']<.1
            and self.legacy['value']['phase']==0 and self.legacy['value']['stop_confirmed'])

    def source_endpoint(self,node_name,node_namespace,publisher,setpoint=False):
        key=(node_name,node_namespace,publisher,setpoint);now=time.monotonic()
        cached=self.endpoint_cache.get(key)
        if cached is not None and now-cached[0]<.05:return cached[1]
        topic=self.c['axes']['3']+('/setpoint'if setpoint else'/control')
        typ='dm_motor_interfaces/msg/'+('MotorSetpoint'if setpoint else'MotorRequest')
        query=(self.node.get_publishers_info_by_topic if publisher else self.node.get_subscriptions_info_by_topic)
        result=[dict(node_name=v.node_name,node_namespace=v.node_namespace,gid=list(v.endpoint_gid))
                for v in query(topic) if v.node_name==node_name and v.node_namespace==node_namespace
                and v.topic_type==typ]
        self.endpoint_cache[key]=(now,result);return result

    def send(self,axis,kind,operation=0,**values):
        if self.role=='monitor':require(kind==2 and operation==2 and not values,'Monitor is STOP-only')
        else:
            allowed=((kind==12 and self.c.get('post_stop_output'))or kind in(1,4,5,7)or(kind==3 and values.get('write',False)is False)
                     or(kind==2 and operation in(1,2,4)))
            joint_a=self.c.get('joint_damping')and axis==1 and kind==2 and operation==1 and not values
            require(allowed and(axis==3 or(kind==2 and operation==2)or joint_a),'Parent command outside bounded diagnostic')
            if kind==2 and operation==1:
                require(not any(v['axis']==axis and v['kind']==2 and v['operation']==1 for v in self.controls),'Repeated ENABLE')
                if joint_a:require(self.p.a.arm_at is not None,'A ENABLE before joint arm')
                elif self.c.get('joint_damping'):require(self.p.a.prepared(time.monotonic()),'C ENABLE before A damping')
            if kind==2 and operation==4:require(values.get('mode')in(1,4),'Unsupported mode')
        if kind==12:
            import native_disabled_output_tail as tail
            require(not self.disabled_read_attempted and tail.allowed(self.p,self.states[3]['value'],time.monotonic()),'Disabled output read outside finite C-off interval')
        self.sequence+=1
        msg=self.Request(client_id=self.source,request_id=self.sequence,valid_for=.05 if kind==12 else .1,kind=kind,operation=operation,**values)
        msg.header.stamp=self.node.get_clock().now().to_msg()
        d=dict(axis=axis,kind=kind,operation=operation,request=self.convert(msg),at=time.monotonic())
        if kind==12:
            tail.validate_request(d['request'],self.c['source'])
            self.disabled_read_attempted=True;self.disabled_read_at=d['at']
        if kind==4 and self.before_source_publish is not None:
            require(self.p.armed_at is None,'Source preparation after ARM')
            self.source_plan=d['request'];self.before_source_publish(d['request'])
        if kind==7:
            self.p.accept_task(d['request'],d['at'],self.c['source'])
            require(self.before_task_publish is not None,'Independent task-plan acknowledgement missing')
            self.before_task_publish(d['request'])
        self.controls.append(d);self.record('request',d);self.pubs[axis].publish(msg)
        return self.sequence

    def stop(self):
        self.stops+=1
        if self.c.get('joint_damping'):self.p.seal_a(time.monotonic())
        for a in(1,2,3):self.send(a,2,2)

    def disabled_tail_audit(self):
        if not self.c.get('post_stop_output') or self.p.fc is None:return dict(required=False,passed=False)
        import native_disabled_output_tail as tail
        try:return dict(required=True,**tail.audit(self.rows,self.p.summary(),self.c['source'],self.c['epoch']))
        except BaseException as error:return dict(required=True,passed=False,error=repr(error))

    def stream_hold_audit(self):
        if not self.c.get('stream_hold_probe') or self.p.failure is not None:return dict(required=False,passed=False)
        from native_stream_hold_probe import audit_stream_hold
        if self.c.get('dwell_relative_position_probe'):
            from native_dwell_relative_position_probe import audit_dwell as audit_stream_hold
        try:return dict(required=True,**audit_stream_hold(self.rows,self.c['source'],self.c['epoch'],self.p.summary()))
        except BaseException as error:return dict(required=True,passed=False,error=repr(error))

    def close(self,out,extra):
        self.closed=True
        self.node.destroy_node();self.rclpy.shutdown()
        with gzip.open(out/'records.jsonl.gz','xt',compresslevel=1)as f:
            for row in self.rows:f.write(json.dumps(row,separators=(',',':'))+'\n')
        write(out/'RESULT.json',dict(proof=self.p.summary(),disabled_output_tail=self.disabled_tail_audit(),stream_hold_output=self.stream_hold_audit(),controls=self.controls,source_seen=self.source_seen,
            source_retired=sorted(self.source_retired),rows=len(self.rows),**extra))


def monitor(c,out):
    out.mkdir();o=Observation(c,'monitor');boot=time.monotonic();last_ping=boot;pending=b''
    ready=False;done=False;finish=False;stopped=False;signal_seen=[];probe_tail=False;failed_at=None;maintenance_end=None;maintenance_begin=None
    discovery=None;source_discovered=False;release_confirmed=False;a_tail_announced=False;a_prepared_announced=False
    maintenance_ready_phase=None;motion_prepare=None;release_pending=None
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
                    elif kind=='SOURCE_DISCOVER':
                        require(ready and o.ready() and o.p.armed_at is None and discovery is None and not source_discovered,
                                'Source discovery outside disabled preparation')
                        discovery=dict(cmd,deadline=now+8.)
                    elif kind=='ARM':
                        require(maintenance_begin is None,'ARM during pending maintenance')
                        require(ready and o.ready(4),'Monitor not ready in mode4')
                        require(len(o.source_seen)>=3 and now-o.source_seen[-1]['at']<.2,'Source path unproved/stale before ARM')
                        own=o.states[3]['value']['absolute_position'];require(abs(cmd['anchor']-own)<=2*POSITION_BIN,'ARM anchor disagrees with independent State')
                        o.p.arm(time.monotonic(),own);emit('ARMED',anchor=own)
                    elif kind=='MOTION_PREPARE':
                        require(c.get('witnessed_release')and ready and o.p.armed_at is None
                                and o.p.maintenance is None and motion_prepare is None,'Native readiness request outside disabled preparation')
                        motion_prepare=now+.05
                    elif kind=='SOURCE_PLAN':
                        require(ready and source_discovered and o.ready()and o.p.armed_at is None,'Source plan outside disabled preparation')
                        require(o.source_plan is None,'Previous source canary unobserved')
                        request=cmd['request']
                        require(request['kind']==4 and request['operation']==0 and not request['write']
                            and request['client_id']==c['source'],'Source plan is not a read-only capability request')
                        o.source_plan=request;emit('SOURCE_PLANNED',request_id=request['request_id'])
                    elif kind=='SOURCE_RETIRE':
                        o.retire_canary(cmd['request_id']);emit('SOURCE_RETIRED',request_id=cmd['request_id'])
                    elif kind=='MAINTENANCE_BEGIN':
                        require(ready and len(o.source_seen)>=2 and o.p.maintenance is None and maintenance_begin is None,
                                'Maintenance lacks source preparation or is already pending')
                        require(cmd['phase_id']==len(o.p.maintenance_history)+1,'Maintenance phase identity mismatch')
                        maintenance_begin=dict(cmd,deadline=now+.05)
                    elif kind=='MAINTENANCE_END':
                        require(o.p.maintenance is not None and cmd['phase_id']==len(o.p.maintenance_history)+1,
                                'Unexpected maintenance completion request')
                        maintenance_end=cmd['phase_id']
                    elif kind=='PROBE_TAIL':
                        require((c.get('source_probe_only')or c.get('mode_probe_only'))and o.p.armed_at is None and o.ready(1)
                            and len(o.source_seen)==3,'Invalid disabled source-probe finish')
                        probe_tail=True
                    elif kind=='TASK_PLAN':
                        require(ready and o.p.fc is not None,'Task plan before confirmed activation')
                        o.p.accept_task(cmd['request'],time.monotonic(),c['source'])
                        emit('TASK_PLANNED',task_id=o.p.task_id)
                    elif kind=='STREAM_HOLD_PLAN':
                        require(c.get('stream_hold_probe') and ready and o.p.failure is None,'Unexpected stream hold plan')
                        o.p.begin_stream_hold(cmd['definition'],time.monotonic(),c['source']);emit('STREAM_HOLD_PLANNED')
                    elif kind=='RELEASE_PLAN':
                        require(c.get('current_release')and ready and o.p.failure is None
                                and release_pending is None and o.p.release is None,'Unexpected release plan')
                        if c.get('witnessed_release'):release_pending=cmd['definition']
                        else:
                            o.p.begin_release(cmd['definition'],time.monotonic(),c['source']);emit('RELEASE_PLANNED')
                    elif kind=='A_STOP':
                        require(c.get('joint_damping') and a_tail_announced and 0<=now-cmd['at']<.02,'Invalid A STOP fence')
                        require(o.p.a_tail_ready(now),'A damped tail lost before STOP')
                        o.p.seal_a(cmd['at']);emit('A_STOP_SEALED')
                    elif kind=='FINISH':
                        require(done and o.p.fresh_off(now),'FINISH before independent off tail')
                        finish=True
                    else:raise RuntimeError('Unknown parent message')
                except BaseException as e:o.p.fail(repr(e))
            if signal_seen:o.p.fail('Monitor signal '+str(signal_seen[0]))
            if release_pending is not None and not o.p.failure:
                try:
                    if o.p.release_inputs_ready(release_pending,time.monotonic()):
                        o.p.begin_release(release_pending,time.monotonic(),c['source'])
                        release_pending=None;emit('RELEASE_PLANNED')
                except BaseException as e:o.p.fail(repr(e))
            if discovery is not None and not o.p.failure:
                endpoints=o.source_endpoint(discovery['node_name'],discovery['node_namespace'],True)
                stream_endpoints=(o.source_endpoint(discovery['node_name'],discovery['node_namespace'],True,True)
                    if c.get('current_release')else True)
                if endpoints and stream_endpoints and o.ready():
                    o.record('source_writer_discovered',endpoints);emit('SOURCE_DISCOVERED',endpoints=endpoints)
                    source_discovered=True;discovery=None
                elif now>discovery['deadline']:o.p.fail('Parent DDS writer discovery deadline8s')
            if maintenance_begin is not None and not o.p.failure:
                if now>maintenance_begin['deadline']:o.p.fail('Independent disabled readiness deadline50ms')
                elif o.ready():
                    o.p.begin_maintenance(now,maintenance_begin['mode']);done=False;maintenance_end=None
                    emit('MAINTENANCE_BEGUN',phase_id=maintenance_begin['phase_id']);maintenance_begin=None
            phase_id=len(o.p.maintenance_history)+1
            if (not o.p.failure and o.p.maintenance is not None and maintenance_ready_phase!=phase_id
                    and o.p.maintenance_settled(now) and o.ready(o.p.maintenance['mode'])):
                maintenance_ready_phase=phase_id
                emit('MAINTENANCE_READY',phase_id=phase_id,raw_ns=o.p.latest[3]['ns'])
            if maintenance_end is not None and o.p.maintenance_settled(now)and o.ready(o.p.maintenance['mode']):
                try:
                    o.p.end_maintenance(now);emit('MAINTENANCE_ENDED',phase_id=maintenance_end)
                except BaseException as e:o.p.fail(repr(e))
                maintenance_end=None
            if motion_prepare is not None and not o.p.failure:
                if now>motion_prepare:o.p.fail('Independent native motion readiness deadline50ms')
                elif o.ready(4)and o.p.native_ready(now,disabled=True):
                    emit('MOTION_PREPARED',native_counts=o.p.motion.last_count);motion_prepare=None
            if not ready:
                native_ready=(not c.get('witnessed_release')or o.p.native_ready(now,disabled=True))
                if o.ready()and native_ready:ready=True;o.p.watching=True;emit('READY')
                elif now-boot>8.:o.p.fail('Monitor readiness timeout')
            if ready and not finish and now-last_ping>.2:o.p.fail('Parent heartbeat200ms expired')
            if c.get('joint_damping') and not a_prepared_announced and o.p.failure is None and o.p.a.prepared(now):
                a_prepared_announced=True;emit('A_PREPARED',fc_ns=o.p.a.fc_ns,wire_ns=o.p.a.first_damping_ns)
            if c.get('joint_damping') and not a_tail_announced and o.p.a_tail_ready(now):
                a_tail_announced=True;emit('A_DAMPED_TAIL',coff_ns=o.p.coff)
            if c.get('current_release')and o.p.release is not None and o.p.coff is not None and not release_confirmed and not o.p.failure:
                try:
                    r=o.p.completed_release(source_loss=c.get('private_release_fault')=='source_loss')
                    release_confirmed=True;emit('RELEASE_CONFIRMED',last_sequence=r['last_sequence'],last_current=r['last_current'])
                except BaseException as e:o.p.fail(repr(e))
            if o.p.failure and not stopped:
                failed_at=now;maintenance_begin=None;o.p.abort_maintenance(now);o.stop();stopped=True;emit('STOP_REQUESTED',reason=o.p.failure)
            # Failure remains recorded; raw fresh disabled closure can still complete.
            need_tail=o.p.coff is not None or stopped or probe_tail
            if need_tail and o.p.tail_after_ns is None:o.p.begin_tail(now)
            if need_tail and o.p.maintenance is None and o.p.tail_span(now)>=5. and not done:
                if c.get('zero_speed_probe') and o.p.fc is not None and o.p.failure is None:o.p.completed_probe()
                done=True;emit('OFF_TAIL',duration=o.p.tail_span(now),failure=o.p.failure)
            if stopped and failed_at is not None and now-failed_at>.1 and o.stops<3 and not o.p.fresh_off(now):o.stop()
            if done and(finish or o.p.failure):break
            time.sleep(.0002)
        require(done,'Independent five-second disabled tail missing')
    except BaseException as e:
        o.p.fail(repr(e))
        if not stopped:o.stop();stopped=True
    finally:
        o.close(out,dict(role='monitor',done=done,stopped=stopped,finished=finish,private=c['private'],signals=signal_seen,
            release_confirmed=release_confirmed))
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
    token='';events=[];signal_seen=[];tracking_passed=None;release_passed=False;zero_probe_passed=False;gc.disable()
    for sig in(signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda s,f:signal_seen.append(s))
    def event(name,**values):events.append(dict(name=name,at=time.monotonic(),**values))
    def pump(check=True):
        o.pump()
        if c.get('joint_damping'):o.publish_a()
        if guard:guard.pump()
        if signal_seen:o.p.fail('Parent signal '+str(signal_seen[0]))
        if check:
            require(o.p.failure is None,o.p.failure)
            if guard:
                require(not guard.has('STOP_REQUESTED'),'Independent monitor requested STOP')
                require(guard.p.poll()is None or guard.has('OFF_TAIL'),'Independent monitor exited before disabled closure')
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
    def collect_disabled_output(check=True):
        if not c.get('post_stop_output') or o.p.fc is None or o.disabled_read_attempted:return
        import native_disabled_output_tail as tail
        if not check and guard and guard.p.poll() is None:
            wait(lambda:guard.has('STOP_REQUESTED'),.03,False)
            stop_at=next(v['at'] for v in guard.rows if v.get('type')=='STOP_REQUESTED')
            # A failed epoch already commanded both STOPs. Let the independent
            # STOP dispatch finish before starting a read that another STOP retires.
            wait(lambda:time.monotonic()>=stop_at+.006,.02,False)
        wait(lambda:tail.allowed(o.p,o.states[3]['value'],time.monotonic())
             and o.output81_reply_ns>=o.output81_query_ns,.06,check)
        call(12,1,check=check,duration=tail.DURATION,addresses=[81])
        event('disabled_output_started',coff_ns=o.p.coff,request_at=o.disabled_read_at)
        wait(lambda:time.monotonic()>=o.disabled_read_at+tail.DURATION+.10,2.2,check)
        event('disabled_output_collected',request_at=o.disabled_read_at,collection_finished=time.monotonic())
        # Audit only after all axes are off: scanning raw history can stall A's live damping source.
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
        addresses=[9,10,26,32,80]if c.get('integral_comparison')else[9,10,32,80]
        if c.get('speed_proportional_comparison')or c.get('zero_speed_probe'):addresses.insert(2,25)
        start=time.monotonic_ns();r=call(3,addresses=addresses,check=check)
        require(len(r['operation_ids'])==len(addresses),'Read batch size changed')
        values={}
        for rid,op in zip(addresses,r['operation_ids']):
            item=operation_done(op,check);require(item['address']==rid,'Read address mismatch');values[str(rid)]=item
        require(values['9']['raw_value']==2000 and struct.unpack('<f',struct.pack('<I',values['32']['raw_value']))[0]==40.,'C watchdog/bandwidth changed')
        if(c.get('speed_proportional_comparison')or c.get('zero_speed_probe'))and check:
            from native_mode4_speed_gain import CANDIDATE
            require(values['25']['raw_value']==(c.get('stationary_speed_gain_raw',0) if c.get('zero_speed_probe')else CANDIDATE),'Speed gain operation readback differs')
        event('readback',start_ns=start,values=values);return values
    def prepare_mode(value):
        # Raw disabled RX, State and broker quietness have independent publication
        # schedules. Wait for their conjunction before requesting maintenance.
        # Broker quiet status is published every50ms and may lag disabled RX.
        # No mode write or enable is allowed until the original ready gate passes.
        wait(lambda:o.ready(),.20)
        phase_id=len(o.p.maintenance_history)+1
        o.p.begin_maintenance(time.monotonic(),value)
        guard.send('MAINTENANCE_BEGIN',phase_id=phase_id,mode=value)
        wait(lambda:any(v.get('type')=='MAINTENANCE_BEGUN'and v.get('phase_id')==phase_id for v in guard.rows),.05)
        setmode(value)
        # Mode changes temporarily interrupt C feedback. Do not start the
        # integral-read batch until both raw readers regain strict freshness.
        wait(lambda:o.ready(value) and o.p.maintenance_settled(time.monotonic()) and any(
            v.get('type')=='MAINTENANCE_READY' and v.get('phase_id')==phase_id
            for v in guard.rows),.35)
        registers=readregs();require(registers['10']['raw_value']==value,'Mode batch readback mismatch')
        wait(lambda:o.ready(value)and o.p.maintenance_settled(time.monotonic()),.35)
        guard.send('MAINTENANCE_END',phase_id=phase_id)
        wait(lambda:any(v.get('type')=='MAINTENANCE_ENDED'and v.get('phase_id')==phase_id for v in guard.rows),.1)
        require(o.ready(value),'Strict disabled feedback lost at maintenance completion')
        o.p.end_maintenance(time.monotonic());event('maintenance_completed',phase_id=phase_id,mode=value)
        return registers
    try:
        o=Observation(c,'parent')
        wait(lambda:o.ready(1)and(not c.get('witnessed_release')or o.p.native_ready(time.monotonic(),disabled=True)),8.)
        # Discovery settling is read-only; failures do not permit ENABLE retries.
        settle=time.monotonic()+2.
        wait(lambda:time.monotonic()>=settle,2.5)
        call(4)
        # Starting another Python/DDS process may block this thread briefly.
        # No lease/mode/enable is allowed during startup. Enter strict callback
        # supervision only once both observers are running with fresh off data.
        guard=MonitorChild(config,out);wait(lambda:guard.has('READY')and o.ready(1),10.)
        o.p.watching=True
        require(guard.p.poll()is None,'Monitor exited before mode preparation')
        # Broker/State readiness does not imply discovery of this specific
        # parent writer by the newly started independent reader. Wait for both
        # endpoint views while disabled, then prove delivery with fresh canaries.
        guard.send('SOURCE_DISCOVER',node_name=o.node.get_name(),node_namespace=o.node.get_namespace())
        wait(lambda:guard.has('SOURCE_DISCOVERED')and bool(o.source_endpoint(
            'native_mode4_monitor_'+str(guard.p.pid),'/',False))and o.pubs[3].get_subscription_count()>=3
            and(not c.get('current_release')or(bool(o.source_endpoint('native_mode4_monitor_'+str(guard.p.pid),'/',False,True))
                and o.stream_pub.get_subscription_count()>=3)),8.)
        event('source_endpoints_discovered',monitor=o.source_endpoint('native_mode4_monitor_'+str(guard.p.pid),'/',False),
              matched_subscriptions=o.pubs[3].get_subscription_count())
        def confirm_source_plan(request):
            guard.send('SOURCE_PLAN',request=request)
            wait(lambda:any(v.get('type')=='SOURCE_PLANNED'and v.get('request_id')==request['request_id']for v in guard.rows),.05)
        o.before_source_publish=confirm_source_plan
        def source_canary():
            # CAPABILITIES ignores this task-sized payload; it creates no lease,
            # operation or task. The monitor must see the identical DDS message.
            # Only these read-only discovery messages may be retried. Explicitly
            # retire a missed identity before a fresh one; never retry ENABLE or
            # a task, and never let an old late canary count toward admission.
            for attempt in range(5):
                seq=o.send(3,4,token='readonly_payload_size_probe_'+'x'*48)
                deadline=time.monotonic()+.05
                while True:
                    pump()
                    replies=[v['value']for v in o.replies if v['value']['request_id']==seq and v['value']['kind']==4]
                    require(all(r['success']or r['message']=='control requires client ID, sequence and fresh timestamp/validity'
                                for r in replies),'Capability failed for a non-discovery reason')
                    observed=(any(v.get('type')=='SOURCE_SEEN'and v.get('request_id')==seq for v in guard.rows)
                              and any(v['request_id']==seq for v in o.source_seen))
                    if observed and any(r['success']for r in replies):
                        event('source_confirmed',request_id=seq,attempt=attempt+1);return
                    if time.monotonic()>=deadline:break
                    time.sleep(.0002)
                guard.send('SOURCE_RETIRE',request_id=seq)
                wait(lambda:any(v.get('type')=='SOURCE_RETIRED'and v.get('request_id')==seq for v in guard.rows),.05)
                o.retire_canary(seq);event('source_discovery_miss',request_id=seq,attempt=attempt+1)
                if attempt<4:
                    until=time.monotonic()+.1;wait(lambda:time.monotonic()>=until,.15)
            raise RuntimeError('Read-only source discovery exhausted five attempts')
        source_canary()
        settle=time.monotonic()+.05;wait(lambda:time.monotonic()>=settle,.1)
        source_canary()
        if c.get('source_probe_only'):
            settle=time.monotonic()+.05;wait(lambda:time.monotonic()>=settle,.1)
            source_canary();guard.send('PROBE_TAIL')
            wait(lambda:guard.has('OFF_TAIL'),6.)
            require(o.ready(1),'Disabled source probe did not remain in mode1')
            guard.send('FINISH');wait(lambda:guard.p.poll()is not None,2.)
            require(guard.p.returncode==0,'Disabled source probe monitor failed')
            guard.close(out);restored=True;event('source_probe_complete')
            return 0
        mode_attempted=True;registers=prepare_mode(4)
        wait(lambda:o.ready(4),2.)
        source_canary()
        if c.get('mode_probe_only'):
            prepare_mode(1);restored=True;guard.send('PROBE_TAIL')
            wait(lambda:guard.has('OFF_TAIL'),6.)
            require(o.ready(1),'Mode probe lost final strict disabled feedback')
            guard.send('FINISH');wait(lambda:guard.p.poll()is not None,2.)
            require(guard.p.returncode==0,'Mode probe monitor failed')
            guard.close(out);event('mode_probe_complete')
            return 0
        token=call(1,1,owner=c['source'],duration=5. if o.p.extra else 2.)['token'];require(bool(token),'No activation lease')
        if c.get('witnessed_release'):
            guard.send('MOTION_PREPARE')
            wait(lambda:o.p.native_ready(time.monotonic(),disabled=True)and guard.has('MOTION_PREPARED'),.05)
        anchor=o.states[3]['value']['absolute_position'];o.p.arm(time.monotonic(),anchor)
        guard.send('ARM',anchor=anchor);wait(lambda:guard.has('ARMED'),.1)
        require(guard.p.poll()is None,'Monitor lost before ENABLE')
        def confirm_task_plan(request):
            guard.send('TASK_PLAN',request=request)
            wait(lambda:guard.has('TASK_PLANNED'),.05)
            ack=next(v for v in guard.rows if v.get('type')=='TASK_PLANNED')
            require(ack['task_id']==request['request_id'],'Independent task ID mismatch')
        o.before_task_publish=confirm_task_plan
        if c.get('joint_damping'):
            wait(lambda:o.a_pub.get_subscription_count()>=3,.1)
            a_enable=o.send(1,2,1)
            wait(lambda:any(v['value']['request_id']==a_enable and v['kind']=='reply1' for v in o.replies),.05)
            require(all(v['value']['success'] for v in o.replies if v['value']['request_id']==a_enable),'A ENABLE rejected')
            wait(lambda:o.p.a.fc_ns is not None and o.p.latest[1]['status']==1,.04)
            o.a_start=time.monotonic()
            wait(lambda:o.p.a.prepared(time.monotonic()) and any(v.get('type')=='A_PREPARED'
                and 0<=time.monotonic()-v['at']<.02 for v in guard.rows),.05)
            event('a_damping_prepared',proof=o.p.a.summary())
        enabled_attempted=True;event('single_enable_intent',anchor=anchor)
        call(2,1,token=token)
        wait(lambda:o.p.fc is not None and o.states[3]['value']['phase']==2 and o.states[3]['value']['status']==1,.08)
        if not c.get('activation_hold_probe'):
            contract=o.p.task_contract()
            target_position=struct.unpack('<fHH',bytes.fromhex(o.p.first_target))[0] if c.get('zero_speed_probe')else anchor+contract['distance']
            task=o.Task(kind=1,target=o.Target(mode=4,position=target_position,velocity_limit=contract['velocity_limit'],current_ratio=.06),
                duration=o.p.duration,max_velocity=contract['max_velocity'],max_acceleration=contract['max_acceleration'],tolerance=.0008,settling_time=.1)
            accepted=call(7,token=token,task=task);event('move_accepted',task_id=accepted['request_id'],task=o.convert(task))
        if c.get('current_release'):
            if c.get('zero_speed_probe'):
                if c.get('stream_hold_probe'):
                    definition=dict(start=time.monotonic()+.005,source=c['source'],token=token,
                        position=struct.unpack('<fHH',bytes.fromhex(o.p.first_target))[0])
                    if c.get('relative_position_probe'):definition['offset_bins']=list(o.p.OFFSETS)
                    o.p.begin_stream_hold(definition,time.monotonic(),c['source'])
                    guard.send('STREAM_HOLD_PLAN',definition=definition);wait(lambda:guard.has('STREAM_HOLD_PLANNED'),.004)
                    count=3 if c.get('private_release_fault')=='source_loss'else o.p.COUNT
                    for seq in range(1,count+1):
                        due=definition['start']+(seq-1)*.01;wait(lambda:time.monotonic()>=due,.02)
                        require(time.monotonic()-due<.005,'Hold sender missed5ms scheduling margin')
                        target=o.Target(mode=4,position=o.p.position_for(seq),velocity_limit=.02,current_ratio=.06)
                        msg=o.Setpoint(client_id=c['source'],token=token,sequence=seq,valid_for=.03,hold_until_lease_expiry=False,target=target)
                        msg.header.stamp=o.node.get_clock().now().to_msg();o.record('published_setpoint',o.convert(msg));o.stream_pub.publish(msg)
                    event('hold_stream_finished',count=count)
                if c.get('relative_position_probe') and c.get('private_release_fault')!='source_loss':wait(o.p.relative_wire_complete,.005)
                wait(lambda:time.monotonic()>=o.p.fc*1e-9+o.p.HOLD_SECONDS,.10)
                call(2,2)
                wait(lambda:o.p.coff is not None,.05)
                if not c.get('activation_hold_probe'):wait(lambda:o.p.probe_terminal is not None,.01)
                event('zero_speed_probe_observed',result=o.p.completed_probe())
            else:
                import native_mode4_release_plan as plan
                if c.get('witnessed_release'):
                    selected=[]
                    def select_motion():
                        proposal=o.p.propose_release(time.monotonic(),c['source'],token)
                        if proposal is not None:selected.append(proposal);return True
                        return False
                    wait(select_motion,.5);definition=selected[0]
                else:
                    wait(lambda:time.monotonic()>=o.p.task_at+o.p.handover_delay-.005,1.2+o.p.extra)
                    definition=dict(start=time.monotonic()+.005,endpoint=task.target.position,source=c['source'],token=token)
                    if o.p.moving_release:
                        definition.update(reference_ns=o.p.last_target_ns,reference_position=o.p.last_target_q)
                o.p.begin_release(definition,time.monotonic(),c['source'])
                guard.send('RELEASE_PLAN',definition=definition);wait(lambda:guard.has('RELEASE_PLANNED'),.01)
                if c.get('witnessed_release'):
                    require(time.monotonic()-definition['motion_selected_at']<=.004,'Witnessed release ACK missed4ms before dispatch')
                event('release_planned',definition=definition,actual_position_before=o.states[3]['value']['absolute_position'])
                source_loss=c.get('private_release_fault')=='source_loss'
                count=(3 if c.get('witnessed_release')else 11)if source_loss else o.p.release_count
                for seq in range(1,count+1):
                    due=definition['start']+(seq-1)*plan.PERIOD;wait(lambda:time.monotonic()>=due,.02)
                    require(time.monotonic()-due<.005,'Release sender missed5ms scheduling margin')
                    target=o.Target(mode=4,position=o.p.release_position(seq),velocity_limit=o.p.release_velocity_limit,
                        current_ratio=plan.current_ratio(o.p.release_current(seq)))
                    msg=o.Setpoint(client_id=c['source'],token=token,sequence=seq,valid_for=.03,
                        hold_until_lease_expiry=False,target=target)
                    msg.header.stamp=o.node.get_clock().now().to_msg()
                    fault=c.get('private_release_fault')
                    if seq==(14 if o.p.endpoint_dwell else 4):
                        if fault=='stale':msg.header.stamp.sec-=1
                        elif fault=='duplicate':msg.sequence-=1
                        elif fault=='zero':msg.target.current_ratio=0.
                        elif fault=='rebound':msg.target.current_ratio=.06
                        elif fault=='endpoint':msg.target.position+=.001
                        elif fault=='foreign':msg.client_id='foreign_release'
                        elif fault=='held':msg.hold_until_lease_expiry=True
                    o.record('published_setpoint',o.convert(msg));o.stream_pub.publish(msg)
                event('release_source_finished',source_messages=count)
                wait(lambda:o.p.coff is not None,.1)
                release=o.p.completed_release(source_loss=source_loss);event('release_confirmed',release=release,proof=o.p.summary())
                wait(lambda:guard.has('RELEASE_CONFIRMED'),.02)
            if c.get('joint_damping'):
                # Clear C's transient expiry state while A keeps damping.
                # Maintenance still waits for both axes to be disabled.
                call(2,2);call(1,3,token=token);token=''
                collect_disabled_output()
                wait(lambda:o.p.a_tail_ready(time.monotonic()) and guard.has('A_DAMPED_TAIL'),5.1)
                at=time.monotonic();o.p.seal_a(at,normal=True);guard.send('A_STOP',at=at)
                wait(lambda:guard.has('A_STOP_SEALED'),.01)
                event('a_damped_tail_completed',proof=o.p.summary())
            o.stop()
            if token:call(1,3,token=token);token=''
            if c.get('joint_damping'):
                wait(lambda:o.p.a.off_ns is not None,.05)
                o.p.a.closed(time.monotonic())
            registers=prepare_mode(1);require(registers['10']['raw_value']==1,'Release mode1 restoration missing')
            restored=True;wait(lambda:o.ready(1),2.)
            wait(lambda:guard.has('OFF_TAIL'),6.);guard.send('FINISH');wait(lambda:guard.p.poll()is not None,2.)
            require(guard.p.returncode==0,'Independent release monitor failed')
            if c.get('post_stop_output'):
                require(o.disabled_tail_audit()['passed'],'Parent disabled output tail incomplete')
                mon=json.loads((out/'monitor'/'RESULT.json').read_text())
                require(mon['disabled_output_tail']['passed'],'Independent disabled output tail incomplete')
                if c.get('stream_hold_probe'):require(o.stream_hold_audit()['passed'] and mon['stream_hold_output']['passed'],'Active stream-hold output evidence incomplete')
            guard.close(out)
            zero_probe_passed=bool(c.get('zero_speed_probe'));release_passed=not zero_probe_passed
            event('zero_speed_probe_complete' if zero_probe_passed else 'release_complete');return 0
        wait(lambda:o.p.coff is not None and any(v['value']['state']in(2,3,4)for v in o.task_events),1.4)
        require(o.p.enable_count==1 and o.p.seen_enabled and o.p.targets_before>=1 and o.p.targets_after>=1,
                'Activation physical proof incomplete')
        require(o.p.task_at is not None and o.p.fd is not None and 1.19<=(o.p.fd*1e-9-o.p.task_at)<=1.3,
                'Unexpected finite MOVE stop duration')
        outcome=next(v['value']for v in o.task_events if v['value']['state']in(2,3,4))
        tracking_passed=outcome['state']==2 and outcome['result']['success']
        require(tracking_passed or(outcome['state']==3 and outcome['result']['message'].startswith('Task exceeded final tracking')),
                'MOVE failed for an unexpected reason')
        event('finite_move_confirmed',proof=o.p.summary(),task_result=outcome,tracking_passed=tracking_passed)
        # Explicit STOP clears transient expiry explanations; no neutral target is sent.
        o.stop();call(1,3,token=token);token=''
        registers=prepare_mode(1);require(registers['10']['raw_value']==1,'C mode1 restoration missing')
        restored=True;wait(lambda:o.ready(1),2.)
        wait(lambda:guard.has('OFF_TAIL'),6.)
        guard.send('FINISH');wait(lambda:guard.p.poll()is not None,2.)
        require(guard.p.returncode==0,'Independent monitor did not pass')
        guard.close(out);event('complete')
    except BaseException as e:
        failure=repr(e);event('failure',error=failure)
        if o:
            o.p.fail(failure);o.p.abort_maintenance(time.monotonic());o.stop()
            try:
                wait(lambda:o.p.fresh_off(time.monotonic()),2.,False)
                if token:
                    try:call(1,3,token=token,check=False);token=''
                    except BaseException as x:event('lease_cleanup_error',error=repr(x))
                if c.get('post_stop_output') and o.p.fc is not None and o.states[3]['value']['mode']==4:
                    try:collect_disabled_output(False)
                    except BaseException as x:event('disabled_output_failure',error=repr(x))
                # Restore only after confirmed disabled/near-stationary feedback.
                if mode_attempted:
                    # Raw disabled RX can precede the State transition out of
                    # STOPPING. Wait for recovery_ready instead of skipping
                    # restoration based on one earlier State snapshot.
                    stable=[None]
                    def recovery_settled():
                        now=time.monotonic()
                        if not o.recovery_ready(now):stable[0]=None;return False
                        if stable[0]is None:stable[0]=now
                        return now-stable[0]>=.05
                    wait(recovery_settled,2.,False)
                    if o.states[3]['value']['mode']==4:setmode(1,False)
                    registers=readregs(False);restored=registers['10']['raw_value']==1
                if guard and guard.p.poll()is not None and not guard.has('OFF_TAIL'):
                    # A dead monitor cannot certify closure. Retain the failure
                    # and collect a fresh five-second raw tail in the parent.
                    if o.p.tail_after_ns is None:o.p.begin_tail(time.monotonic())
                    wait(lambda:o.p.tail_span(time.monotonic())>=5.,6.,False)
                    event('parent_off_tail_after_monitor_loss',duration=o.p.tail_span(time.monotonic()))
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
        if o:o.close(out,dict(role='parent',passed=failure is None and(tracking_passed is True or release_passed or zero_probe_passed or c.get('source_probe_only',False)or c.get('mode_probe_only',False)),
            protocol_completed=failure is None,tracking_passed=tracking_passed,root_failure=failure,events=events,
            restored_mode1=restored,mode_attempted=mode_attempted,enabled_attempted=enabled_attempted,
            current_release=c.get('current_release',False),release_passed=release_passed,zero_speed_probe_passed=zero_probe_passed,
            private=c['private'],source_probe_only=c.get('source_probe_only',False),mode_probe_only=c.get('mode_probe_only',False),
            monitor_live=guard is not None and guard.p.poll()is None))
        gc.enable()
    emit('RESULT',passed=failure is None and tracking_passed is True,tracking_passed=tracking_passed,restored_mode1=restored,error=failure)
    return 0 if failure is None and tracking_passed is True else 1


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--role',choices=('parent','monitor'),required=True)
    args=ap.parse_args();c=json.loads(args.config.read_text())
    require('stationary_speed_gain_raw' not in c or (c.get('zero_speed_probe') and type(c['stationary_speed_gain_raw']) is int and c['stationary_speed_gain_raw'] in (0,997444414)), 'Unsupported stationary speed gain profile')
    require(type(c.get('dwell_relative_position_probe',False))is bool and (not c.get('dwell_relative_position_probe')or c.get('reverse_relative_position_probe')),'Dwell probe requires explicit reverse relative profile')
    require(type(c.get('reverse_relative_position_probe',False))is bool and (not c.get('reverse_relative_position_probe')or c.get('relative_position_probe')),'Reverse probe requires explicit relative profile')
    require(not c.get('relative_position_probe') or c.get('stream_hold_probe'),'Relative probe requires bounded stream profile')
    require(not c.get('stream_hold_probe') or c.get('activation_hold_probe'),'Stream hold requires activation hold profile')
    require(not c.get('activation_hold_probe') or c.get('zero_speed_probe'), 'Activation hold requires the stationary profile')
    if c.get('zero_speed_probe'):
        require(c.get('joint_damping')and c.get('current_release')and c.get('integral_comparison')
                and c.get('a_native_damping')==3 and c.get('move_duration')==1.2 and c.get('post_stop_output')
                and not any(c.get(k)for k in('witnessed_release','speed_proportional_comparison','moving_release','endpoint_dwell','velocity_comparison')),
                'Zero-speed-gain probe must use the separate stationary D3 profile')
    if c.get('post_stop_output'):
        require(c.get('joint_damping') and c.get('current_release'),'Disabled output tail requires joint release profile')
    if c.get('witnessed_release'):
        require(c.get('move_duration')==.85 and c.get('joint_damping')and c.get('a_native_damping')==3
                and c.get('current_release')and c.get('integral_comparison')and not c.get('moving_release')
                and not c.get('endpoint_dwell')and not c.get('velocity_comparison'),'Unsupported witnessed motion profile')
    else:
        require(c.get('move_duration',1.2)in(1.2,3.2)and
                (c.get('move_duration',1.2)==1.2 or c.get('current_release')),'Unsupported finite motion profile')
    require(os.environ.get('ROS_DOMAIN_ID')==str(c['domain'])and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Wrong DDS environment')
    expected=json.loads(Path(c['environment']['path']).read_text())
    require(sha(c['environment']['path'])==c['environment']['sha256']and dict(os.environ)==expected,'Environment changed')
    for ref in c['pins']:require(sha(ref['path'])==ref['sha256'],'Pinned source/config changed: '+ref['path'])
    require(sha(__file__)==c['runner_sha256'],'Runner changed')
    require(not c.get('source_canary_fault')or(c['private']and c['domain']==209),'Source fault injection is private only')
    require(not c.get('source_canary_drop_count')or(c['private']and c['domain']==209),'Source drop injection is private only')
    require(not c.get('private_release_fault')or(c['private']and c['domain']==209),'Release fault injection is private only')
    require(c.get('private_a_fault')in(None,'source_loss','monitor_loss','unobserved') and
            (not c.get('private_a_fault')or(c['private']and c['domain']==209 and c.get('joint_damping'))),'A fault injection is private only')
    require(c.get('private_release_fault')in(None,'source_loss','unobserved','stale','duplicate','zero','rebound','endpoint','foreign','held'),
            'Unknown private release fault')
    if c['private']:require(c['domain']==209 and not c['hardware_admission'],'Private fixture cannot admit hardware')
    else:
        require(c['domain']==0 and c['hardware_admission'],'Hardware admission absent')
        evidence=json.loads(Path(c['private_validation']['path']).read_text())
        require(sha(c['private_validation']['path'])==c['private_validation']['sha256']and evidence['passed'],'Private validation missing')
        require(evidence['runner_sha256']==sha(__file__),'Private validation refers to another runner')
        if c.get('witnessed_release'):
            require(evidence.get('witnessed_release')is True and evidence.get('a_native_damping')==3,
                    'Private validation does not cover witnessed D3 release')
        if c.get('post_stop_output'):
            require(evidence.get('post_stop_output') is True and evidence.get('actual_disabled_tail_passed') is True,
                    'Disabled output tail lacks actual-node closure validation')
        require(bool(c.get('dwell_relative_position_probe'))==bool(evidence.get('dwell_relative_position_probe')),'Private validation uses a different relative dwell')
        require(bool(c.get('reverse_relative_position_probe'))==bool(evidence.get('reverse_relative_position_probe')),'Private validation uses a different relative order')
        require(bool(c.get('relative_position_probe'))==bool(evidence.get('relative_position_probe')),'Private validation uses a different relative-position profile')
        require(bool(c.get('stream_hold_probe'))==bool(evidence.get('stream_hold_probe')),'Private validation uses a different stream hold profile')
        require(bool(c.get('activation_hold_probe'))==bool(evidence.get('activation_hold_probe')),'Private validation uses a different hold/task profile')
        if c.get('zero_speed_probe'):
            require(evidence.get('zero_speed_probe') is True and evidence.get('actual_zero_probe_passed') is True
                    and evidence.get('speed_gain_raw')==c.get('stationary_speed_gain_raw',0)
                    and evidence.get('actual_stationary_gain_transaction_passed',evidence.get('actual_zero_gain_transaction_passed')) is True,
                    'Zero-speed-gain probe lacks matching actual-node and gain validation')
        if c.get('speed_proportional_comparison'):
            from native_mode4_speed_gain import CANDIDATE
            require(evidence.get('speed_proportional_comparison')is True
                    and evidence.get('speed_gain_raw')==CANDIDATE
                    and evidence.get('actual_speed_gain_transaction_passed')is True,
                    'Speed gain comparison lacks actual-node gain and motion validation')
        sys.path[:0]=[c['support_directory'],str(Path(c['support_directory'])/'resume-20261118-contact')]
        import importlib
        support=c.get('support_module','root_session398_ABC_native_observer_support')
        require(support in('root_session398_ABC_native_observer_support','root_session410_ABC_native_observer_support','root_session413_ABC_native_observer_support'),
                'Unsupported hardware binding module')
        z=importlib.import_module(support)
        require(z.D['native_mode4_installed']and z.D['epoch']==c['epoch'],'Wrong actual deployment')
        # Monitor is started while mode1 is disabled. Parent independently rechecks before any operation.
        z.fresh()
        if c.get('witnessed_release') or c.get('zero_speed_probe'):
            import yaml
            row=next(v for v in z.D['selected_driver_records']if '__ns:=/motor_3'in v['identity']['args'])
            parameters=next(iter(yaml.safe_load(Path(row['parameters']['path']).read_text()).values()))['ros__parameters']
            if c.get('zero_speed_probe'):
                require(evidence.get('candidate_driver_sha256')==row['identity']['program_sha256']
                        and z.D.get('disabled_mode4_output_installed'),'Zero-speed-gain probe driver binding differs')
                require(all(parameters.get(k)==v for k,v in dict(mode=1,mode4_safe_activation=True,
                    mode4_activation_velocity_limit=.02,mode4_command_velocity_limit=.04,
                    mode4_activation_current_ratio=.06,mode4_max_position_excursion=.05).items()),'Zero-probe startup envelope differs')
            else:verify_witnessed_driver(evidence,row['identity']['program_sha256'],parameters)
    out=Path(c['output']);gc.disable()
    return monitor(c,out/'monitor')if args.role=='monitor'else parent(c,args.config,out)


if __name__=='__main__':raise SystemExit(main())
