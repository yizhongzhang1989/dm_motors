"""Private paired onset integration; independent raw guardian and immutable configuration."""
from pathlib import Path
import os,sys,time,json,math,gc,hashlib,signal
from collections import deque
from ac_onset_contract import SOURCE,CONTRACT,LIMITS,POSITION_STEP,LEGACY_FIELDS,validate_target,validate_wire,validate_run_mode
from onset_policy import Policy
from onset_native_input import NativeInput
from onset_bootstrap import initial_feedback_ready
from onset_messages import PairedMessages
from onset_reply_filter import reply_client
from session268_a_smoke003 import decode_rx,decode_tx,torque
from onset_coordination import write, directory, WRITE_TIMINGS
def main():
 role,path,digest=sys.argv[1:];assert role in('guardian','source')
 payload=Path(path).read_bytes();assert hashlib.sha256(payload).hexdigest()==digest;c=json.loads(payload);O=Path(c['output'])
 assert O.is_dir()and c['contract']==CONTRACT and c['limits']==LIMITS
 M=directory(c)
 validate_run_mode(c)
 onset_axis=c.get('onset_witness',{}).get('axis',3)
 onset_sensor=c.get('onset_witness',{}).get('sensor','compact')
 joint_motion=onset_sensor=='output81_joint_motion'
 if c.get('source_serialized_frame')and role=='source':
  from onset_frame_cdr import classic_frame
 loop_trace=None
 if c.get('source_timing_trace')and role=='source':
  from onset_loop_trace import SourceLoopTrace
  loop_trace=SourceLoopTrace()
 coupling_identity=None
 heartbeat=None
 stop_recovery=None
 acquisition=None;acquisition_fallback=False;subscription_specs=[];fallback_readers={}
 separated_acquisition=role=='source'and c.get('source_acquisition_process',False)
 observed_fd_loss=None
 if role=='source'and c.get('private_drop_first_observed_stop_fd'):
  from onset_observed_fd_loss import ObservedFdLoss
  observed_fd_loss=ObservedFdLoss()
 assert c['source_publication']=='ASYNCHRONOUS' and c['separate_recorder']
 assert os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE')==('ASYNCHRONOUS'if role=='source'else None)
 assert c['direction']in(-1,1) and c['fault']in('none','moving','startup_both','startup_A','startup_C','guardian_before_arm')
 assert os.environ['ROS_DOMAIN_ID']==str(c['domain'])and not os.environ.get('LD_PRELOAD')
 assert(c['virtual']and c['domain']==209 and c['prefix']=='/session287/ac_onset')or(not c['virtual']and c['domain']==0 and c['prefix']=='')
 for r in c['software'].values():assert hashlib.sha256(Path(r['path']).read_bytes()).hexdigest()==r['sha256']
 assert c['lower']==-334.6834718193886 and c['upper']==-328.99126610741183
 assert c['lower']+.15<c['origins']['2']<c['upper']-.15
 import rclpy
 from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
 from rosidl_runtime_py.convert import message_to_ordereddict as asdict
 from rclpy.serialization import deserialize_message
 from can_bus.msg import Frame,Status
 from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,MotorSetpoint,MotorTarget,MotorOutputPositionObservation,BilateralState
 rclpy.init();node=rclpy.create_node('session287_ac_onset_'+role,enable_rosout=False,start_parameter_services=False)
 reliable=QoSProfile(depth=8192,reliability=ReliabilityPolicy.RELIABLE);best=QoSProfile(depth=8192,reliability=ReliabilityPolicy.BEST_EFFORT)
 latest_state=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)if role=='source'else best
 physical=[];wire=[];completed=[];state_log=[];observations=[];replies=[];requests=[];inputs=[];published=[];marks=[];statuses=[];legacy=[];latest={};states={};last_cmd={};baseline=None;subs=[];controls={};fc={};fd={};armed=False;stopping=False;stop_at=None;stop_requests=[];reqid=0;source_start=None;passed=False;problem=None;checks=0;outcome=None;first_input={};last_input={};input_sequence={1:0,3:0};go_at=None;policy=None;guard_ready=False;tail_witness=None;recorder_identity=None;guardian_identity=None;next_liveness_check=0;pump_peaks={};pump_recent=deque(maxlen=64);pump_calls=0;pump_cursor=0;pump_deadline_yields=0
 bus=c['prefix']+'/can/main';source=SOURCE;client='session287-ac-onset-'+role
 take_timings=deque(maxlen=128)
 def raw(kind,v):
  nonlocal fc,fd,last_cmd
  now=time.monotonic_ns();d=bytes(v.data);assert v.length==8 and not any((v.fd,v.brs,v.extended,v.rtr,v.error,v.channel));row=dict(kind=kind,at=now,id=v.can_id,data=list(d),ns=v.received_steady);wire.append(row)if role=='guardian'else None
  if kind=='RX'and v.can_id==0 and d[0]&15 in(1,2,3)and d[0]>>4<=1:
   if d[0]in(1,2,3)and d[1]==0 and d[2]in(0x33,0x55,0xaa):return
   latest[d[0]&15]=dict(**decode_rx(d),ns=v.received_steady,at=now)
   if(armed or fc)and not stopping:
    r=latest[d[0]&15];i=r['axis']
    assert 0<=now-r['ns']<8000000,('individual raw delivery',i,now-r['ns'])
    assert abs(r['v'])<.5 and r['mos']<(48 if i==3 else 50)and r['rotor']<50
    if i==2:assert r['status']==0
    if baseline is not None:
     active=i not in fd or r['ns']<fd[i]
     limit=LIMITS['B_travel']if i==2 else LIMITS['active_AC_travel']if active else LIMITS['off_AC_travel']
     assert abs(r['p']-baseline[i])<limit,('individual raw travel',i,r['p']-baseline[i])
  if kind!='TX':return
  if d==b'\xff'*7+b'\xfc':assert v.can_id in(1,3),'unexpected enable';fc.setdefault(v.can_id,v.received_steady)
  elif d==b'\xff'*7+b'\xfd':
   if v.can_id in(1,3)and(armed or fc):
    if observed_fd_loss is not None:
     accept,evidence=observed_fd_loss.inspect(v.can_id,v.received_steady,now,[m for m in marks if m['label']=='STOP-RETRY'])
     if not accept:
      marks.append(dict(label='INJECTED-FIRST-OBSERVED-FD-LOSS',**evidence));return
     if v.can_id not in fd:marks.append(dict(label='FD-LOSS-RELEASE',**evidence))
    if role=='source'and c.get('private_drop_initial_stop_fd'):
     retry=next((mark for mark in marks if mark['label']=='STOP-RETRY'),None)
     if retry is None or v.received_steady<retry['requests'][0]['at']:
      marks.append(dict(label='INJECTED-INITIAL-FD-LOSS',axis=v.can_id,ns=v.received_steady,at=now));return
    fd.setdefault(v.can_id,v.received_steady)
  elif v.can_id in(1,2,3):
   assert v.can_id in(1,3)and d[:7]!=b'\xff'*7,'unexpected motion output';last_cmd[v.can_id]=row
   validate_wire(v.can_id,d)
  elif v.can_id==2047:assert d[0]in(1,2,3)and d[1]==0 and(d[2]==0xcc or(d[2]==0x33 and d[3]in(7,9,10,21,22,23,32,80,81))),'unexpected register query/write'
  elif v.can_id in(257,513,769,258,514,770,259,515,771):assert d==b'\xff'*7+b'\xfd'
  else:raise AssertionError(('unexpected TX',v.can_id,list(d)))
 def state(i,v):
  now=time.monotonic_ns();states[i]=(now,v);state_log.append(dict(axis=i,at=now,value={k:getattr(v,k)for k in('phase','status','position','velocity','active_source','target_active','feedback_receive_time','feedback_count','absolute_position_valid','host_fault','device_fault','error','ready','simulated','feedback_fresh','output_inhibited')}))if role=='guardian'else None
 def input_message(i,v):
  now=time.monotonic_ns();assert v.client_id==source and v.valid_for==.03
  assert v.request_id==v.sequence and not v.token and not v.hold_until_lease_expiry
  assert v.sequence==input_sequence[i]+1;input_sequence[i]=v.sequence
  validate_target(i,v.sequence,dict(asdict(v.target)),c['direction'])
  first_input.setdefault(i,now);last_input[i]=now;inputs.append(dict(axis=i,at=now,value=asdict(v))if role=='guardian'else dict(axis=i,at=now))
 def reply_message(i,data):
  now=time.monotonic_ns()
  if reply_client(data)!=client:return
  v=deserialize_message(data,MotorReply);assert v.client_id==client
  if separated_acquisition and acquisition_fallback:
   previous=next((r for r in replies if r['axis']==i and r['value']['request_id']==v.request_id),None)
   if previous is not None:
    assert previous['value']==asdict(v),'Conflicting fallback reply';return
  replies.append(dict(axis=i,at=now,value=asdict(v)))
 def sub(typ,topic,cb,q=best,serialized=False):
  subscription_specs.append((typ,topic,cb,q,serialized))
  if separated_acquisition:
   from types import SimpleNamespace
   reader=SimpleNamespace(msg_type=typ,topic_name=topic,raw=serialized)
   if typ.__name__=='MotorReply' or topic==bus+'/wire_tx':
    # Keep local reply and actual TX readers before any operation, but never
    # take from them on the active path. Otherwise first STOP replies/FD can
    # arrive before recovery readers exist. RX/state still start fresh.
    fallback_readers[topic]=node.create_subscription(typ,topic,cb,q,raw=serialized)
  else:reader=node.create_subscription(typ,topic,cb,q,raw=serialized)
  subs.append((reader,cb))
 for kind,topic in [('TX','wire_tx'if c['virtual']else'tx_observed'),('RX','rx')]:
  if c.get('source_serialized_frame')and role=='source':sub(Frame,bus+'/'+topic,lambda data,k=kind:raw(k,classic_frame(data)),serialized=True)
  else:sub(Frame,bus+'/'+topic,lambda v,k=kind:raw(k,v))
 sub(Status,bus+'/status',lambda v:statuses.append(dict(at=time.monotonic_ns(),value=asdict(v))),QoSProfile(depth=16,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
 for i in(1,2,3):
  ep=c['prefix']+'/motor_'+str(i);controls[i]=node.create_publisher(MotorRequest,ep+'/control',reliable);sub(MotorState,ep+'/state',lambda v,i=i:state(i,v),latest_state);sub(MotorReply,ep+'/control_result',lambda data,i=i:reply_message(i,data),reliable,True)
 for i in(1,3):
  sub(MotorOutputPositionObservation,c['prefix']+'/motor_'+str(i)+'/output_position_observation',lambda v,i=i:observations.append(dict(axis=i,at=time.monotonic_ns(),value=asdict(v))))
  if role=='guardian':sub(MotorSetpoint,c['prefix']+'/motor_'+str(i)+'/target',lambda v,i=i:input_message(i,v),reliable)
 if not c['virtual']:sub(BilateralState,'/bilateral_control/state',lambda v:legacy.append(dict(at=time.monotonic_ns(),value={k:getattr(v,k)for k in LEGACY_FIELDS})))
 targets={i:node.create_publisher(MotorSetpoint,c['prefix']+'/motor_'+str(i)+'/target',reliable)for i in(1,3)}if role=='source'else{}
 outgoing=PairedMessages(source,MotorSetpoint,MotorTarget)if role=='source'else None
 def pump(deadline=None):
  nonlocal pump_calls,pump_cursor,pump_deadline_yields
  begun=time.monotonic_ns();pump_calls+=1
  # Resume at the next subscription after a deadline yield; no queue is starved.
  try:
   if separated_acquisition and not acquisition_fallback:
    assert acquisition is not None
    for _ in range(8*len(subs)):
     if deadline is not None and time.monotonic_ns()>=deadline:
      pump_deadline_yields+=1;return
     started=time.monotonic_ns();cpu_started=time.thread_time_ns()
     try:index,data=acquisition.take()
     except BlockingIOError:break
     s,cb=subs[index];cb(data if s.raw else deserialize_message(data,s.msg_type))
     span=time.monotonic_ns()-started;cpu_span=time.thread_time_ns()-cpu_started
     if span>=250000:take_timings.append(dict(topic='acquisition:'+s.topic_name,at=started,wall_ns=span,cpu_ns=cpu_span,received=True))
     if index not in pump_peaks or span>pump_peaks[index]['duration']:pump_peaks[index]=dict(topic=s.topic_name,at=started,duration=span,count=1)
    return
   for _ in range(8):
    progressed=False
    for _ in subs:
     if deadline is not None and time.monotonic_ns()>=deadline:
      pump_deadline_yields+=1;return
     index=pump_cursor;pump_cursor=(pump_cursor+1)%len(subs);s,cb=subs[index]
     started=time.monotonic_ns();cpu_started=time.thread_time_ns()
     with s.handle:got=s.handle.take_message(s.msg_type,s.raw)
     if got is not None:progressed=True;cb(got[0])
     span=time.monotonic_ns()-started;cpu_span=time.thread_time_ns()-cpu_started
     if span>=250000:take_timings.append(dict(topic=s.topic_name,at=started,wall_ns=span,cpu_ns=cpu_span,received=got is not None))
     if got is None:continue
     if index not in pump_peaks or span>pump_peaks[index]['duration']:
      pump_peaks[index]=dict(topic=s.topic_name,at=started,duration=span,count=1)
    if not progressed:break
  finally:
   duration=time.monotonic_ns()-begun
   if duration>1000000:pump_recent.append(dict(at=begun,duration=duration))
 def recovery_acquisition(reason):
  nonlocal acquisition_fallback,subs,pump_cursor
  if not separated_acquisition or acquisition_fallback:return
  assert stopping, 'Direct DDS fallback only after immediate STOP'
  acquisition_fallback=True;pump_cursor=0
  mark=dict(label='ACQUISITION-RECOVERY',at=time.monotonic_ns(),reason=reason)
  marks.append(mark)
  if acquisition is not None:acquisition.fallback=mark
  # Retain local reply/TX evidence; fresh RX/state readers avoid replaying the
  # acquisition backlog. All own STOP replies and actual FD remain required.
  subs=[(fallback_readers[topic]if topic in fallback_readers else node.create_subscription(typ,topic,cb,q,raw=serialized),cb)
        for typ,topic,cb,q,serialized in subscription_specs]
 def request(op,axes=(1,3)):
  nonlocal reqid
  result=[]
  for i in axes:
   reqid+=1;q=MotorRequest(client_id=client,request_id=reqid,valid_for=.05,kind=2,operation=op);q.header.stamp=node.get_clock().now().to_msg();at=time.monotonic_ns();controls[i].publish(q);row=dict(axis=i,id=reqid,operation=op,at=at);requests.append(row);result.append(row)
  return result
 def stop(reason):
  nonlocal stopping,stop_at,stop_requests
  if not stopping:
   stopping=True;stop_at=time.monotonic_ns();marks.append(dict(label='STOP',at=stop_at,reason=reason));stop_requests=request(2,(1,2,3))
   if loop_trace is not None:loop_trace.freeze(reason,stop_at*1e-9)
 def off():
  now=time.monotonic_ns()
  return len(latest)==len(states)==3 and all(v['status']==0 and 0<=now-v['ns']<20000000 for v in latest.values())and all(v.phase==v.status==0 and not any((v.target_active,v.active_source,v.task_active,v.host_fault,v.device_fault,v.error))and v.feedback_fresh for _,v in states.values())
 def guard():
  nonlocal checks,next_liveness_check
  tracing=loop_trace if source_start is not None else None
  token=tracing.enter(7)if tracing is not None else None
  if role=='source':assert not(M/'GUARDIAN-FAILED.json').exists(),'independent guardian failed'
  if 'private_coupling'in c:assert not(M/'COUPLING-FAILED.json').exists(),'private coupling failed'
  now=time.monotonic_ns();assert len(latest)==len(states)==3 and statuses
  assert not(M/'RECORDER-FAILED.json').exists(),'independent recorder failed'
  if tracing is not None:tracing.leave(7,token)
  token=tracing.enter(8)if tracing is not None else None
  if not stopping and heartbeat is not None and role=='source':
   now=heartbeat.check()
  elif not stopping and now>=next_liveness_check:
   for identity in(recorder_identity,guardian_identity,coupling_identity):
    if identity is not None:
     st=Path('/proc',str(identity['pid']),'stat').read_text().split(') ')[1].split()
     assert st[19]==str(identity['start_ticks'])and st[0]not in('T','t','Z','X'),'required observer is not live'
   next_liveness_check=now+2000000
  if not stopping and acquisition is not None:acquisition.check()
  if tracing is not None:tracing.leave(8,token)
  token=tracing.enter(9)if tracing is not None else None
  busstate=statuses[-1];assert now-busstate['at']<2000000000 and busstate['value']['ready']and not busstate['value']['error']and busstate['value']['observer_dropped']==0
  if not c['virtual']:
   assert legacy and now-legacy[-1]['at']<100000000
   v=legacy[-1]['value'];assert v['phase']==0 and v['controller_source']=='bilateral_b38c17e24969a0fc'and v['command_count']==10637 and v['disturbance_id']==6 and v['angle_offset_id']==0 and not v['disturbance_active']and not v['angle_offset_active']and v['angle_offset_target']==0.
  if tracing is not None:tracing.leave(9,token)
  token=tracing.enter(11)if tracing is not None else None
  for i in(1,2,3):
   r=latest[i];at,v=states[i];assert 0<=now-r['ns']<20000000 and 0<=r['at']-r['ns']<8000000,('raw freshness',i,now-r['ns'],r['at']-r['ns'])
   assert 0<=now-at<20000000 and v.feedback_fresh and v.ready and v.simulated==c['virtual']and not any((v.error,v.host_fault,v.device_fault,v.output_inhibited))
   assert(v.pmax,v.vmax,v.tmax,v.direction,v.software_offset)==(12.5,50.,10.,1.,0.)and v.absolute_position_valid
   assert abs(r['v'])<.5 and r['mos']<(48 if i==3 else 50)and r['rotor']<50
   delta=r['p']-baseline[i]
   assert abs(delta)<(LIMITS['B_travel'] if i==2 else LIMITS['active_AC_travel'] if i not in fd else LIMITS['off_AC_travel']),('axis travel',i,delta)
   if i==2:
    absolute=c['origins']['2']+delta;assert c['lower']+.15<absolute<c['upper']-.15
   if i==2:assert r['status']==0 and v.phase==v.status==0 and not v.target_active and not v.active_source
  if tracing is not None:tracing.leave(11,token)
  token=tracing.enter(12)if tracing is not None else None
  if armed or fc:
   checks+=1
   if not fd:
    if go_at is not None and len(first_input)<2:assert now-go_at<50000000,'no first target startup deadline'
    for i,enabled in fc.items():
     assert now-enabled<3700000000,'absolute enable duration'
     if i in first_input:assert now-last_input[i]<20000000,'source target stream expired'
   for i,cmd in last_cmd.items():assert abs(torque(cmd['data'],latest[i]['p'],latest[i]['v']))<=.8,'full native torque'
   for i in(1,3):
    if i not in fd and i in first_input and now-first_input[i]>50000000:
     valid=[x for x in observations[-16:]if x['axis']==i and x['value']['valid']]
     assert valid,'output81 missing'
     nv=valid[-1]['value'];assert nv['motor_id']==i and nv['register_address']==81 and nv['sensor']=='output_encoder'and nv['source_id']==source and 0<=now-nv['rx_steady']<20000000,'output81 identity/freshness'
     assert c['virtual']or nv['bus_epoch']==c['epoch']
  if tracing is not None:tracing.leave(12,token)
  if heartbeat is not None and role=='guardian'and not stopping:heartbeat.beat(now)
 def wait(predicate,seconds,label,checking=False):
  end=time.monotonic()+seconds
  while not predicate():
   assert time.monotonic()<end,label;pump()
   if checking:guard()
   time.sleep(.0001)
 def confirmed():
  return len(fd)==2 and off()and all(any(v['axis']==q['axis']and v['value']['client_id']==client and v['value']['request_id']==q['id']and v['value']['success']for v in replies)for q in stop_requests)
 def emergency_confirmation():
  nonlocal stop_recovery
  if not c.get('bounded_stop_recovery'):
   wait(confirmed,1.,'emergency alloff and FD confirmation');return
  from onset_stop_recovery import StopRecovery
  stop_recovery=StopRecovery(time.monotonic_ns())
  while True:
   pump();now=time.monotonic_ns();action=stop_recovery.poll(now,confirmed())
   if action=='done':return
   if action=='retry':
    batch=request(2,(1,2,3));stop_requests.extend(batch)
    marks.append(dict(label='STOP-RETRY',at=now,round=stop_recovery.retries,requests=batch))
   time.sleep(.0001)
 def disabled_tail(checking):
  nonlocal tail_witness
  wait(lambda:len(fd)==2 and off()and all(v['ns']>=max(fd.values())for v in latest.values()),.05,'raw disabled tail origin',checking)
  origin={i:v['ns']for i,v in latest.items()};deadline=time.monotonic()+2.2
  while any(latest[i]['ns']-at<2100000000 for i,at in origin.items()):
   assert time.monotonic()<deadline,'complete raw disabled tail';pump()
   if checking:guard()
   assert off();time.sleep(.0001)
  tail_witness=dict(origin=origin,last={i:v['ns']for i,v in latest.items()})
 try:
  if separated_acquisition:
   from onset_acquisition import AcquisitionClient,catalog
   assert [(s.msg_type.__name__,s.topic_name)for s,_ in subs]==[(v[0],v[1])for v in catalog(c['prefix'])]
   deadline=time.monotonic()+10.
   while not(M/'ACQUISITION-READY.json').exists():
    assert time.monotonic()<deadline and not(M/'ACQUISITION-FAILED.json').exists(),'acquisition startup'
    time.sleep(.001)
   acquisition=AcquisitionClient(c,path,digest)
  gc.collect();gc.disable();wait(lambda:off()and initial_feedback_ready(latest,{i:at for i,(at,_)in states.items()},time.monotonic_ns())and all(v.ready and v.absolute_position_valid and not v.output_inhibited for _,v in states.values())and statuses and statuses[-1]['value']['ready']and not statuses[-1]['value']['error']and(c['virtual']or legacy)and all(p.get_subscription_count()for p in controls.values())and(M/'RECORDER-READY.json').exists(),10.,'fresh disabled endpoints and legacy discovery')
  assert statuses[-1]['value']['backend']==('virtual'if c['virtual']else'serial')
  if not c['virtual']:assert statuses[-1]['value']['epoch']==c['epoch']
  recorder_identity=json.loads((M/'RECORDER-READY.json').read_text())
  if 'private_coupling'in c:
   coupling_identity=json.loads((M/'COUPLING-READY.json').read_text());assert coupling_identity['source']==c['private_coupling']['source']
   expected_coupling=['/usr/bin/python3','-B',c['private_coupling']['source']['path'],path,digest]
   assert Path('/proc',str(coupling_identity['pid']),'cmdline').read_bytes().split(b'\0')[:-1]==[os.fsencode(v)for v in expected_coupling]
  assert recorder_identity['config_sha256']==digest and recorder_identity['epoch']==statuses[-1]['value']['epoch']
  expected=['/usr/bin/python3','-B',c['software']['ac_onset_recorder.py']['path'],'recorder',path,digest]
  assert Path('/proc',str(recorder_identity['pid']),'cmdline').read_bytes().split(b'\0')[:-1]==[os.fsencode(v)for v in expected]
  baseline={i:r['p']for i,r in latest.items()}
  for i in(1,3):assert abs(states[i][1].position-c['origins'][str(i)])<2*POSITION_STEP
  write(M/(role.upper()+'-SCHEDULING-READY.json'),dict(pid=os.getpid(),at=time.monotonic_ns()))
  wait(lambda:(M/(role.upper()+'-SCHEDULING-DONE.json')).exists(),3.,'owned worker scheduling',True)
  assert os.sched_getscheduler(0)==os.SCHED_RR|os.SCHED_RESET_ON_FORK and os.sched_getparam(0).sched_priority==(5 if role=='source'else 4)
  assert os.sched_getaffinity(0)=={12 if role=='source'else 14}
  ready=time.monotonic();wait(lambda:time.monotonic()-ready>=5.1,6.,'quiet startup',True);assert off()
  if role=='guardian':
   if c.get('source_guard_heartbeat'):
    from onset_guard_heartbeat import Heartbeat
    binary=c['software']['heartbeat_binary'];heartbeat=Heartbeat(binary['path'],binary['sha256'],M/'GUARDIAN-HEARTBEAT.bin',os.getpid(),Path('/proc/self/stat').read_text().split()[21],writer=True)
    guard()
   write(M/'GUARDIAN-READY.json',dict(at=time.monotonic_ns(),pid=os.getpid(),start_ticks=Path('/proc/self/stat').read_text().split()[21],baseline=baseline))
   guard_ready=True
   if c['fault']=='guardian_before_arm':raise RuntimeError('injected guardian failure before ARM')
   wait(lambda:(M/'GO.json').exists(),10.,'source GO',True);armed=True;go_at=json.loads((M/'GO.json').read_text())['at'];guard();assert off()
   write(M/'GUARDIAN-ARMED.json',dict(at=time.monotonic_ns(),go_at=go_at,pid=os.getpid()))
   deadline=time.monotonic()+3.8
   while not fd:
    pump();guard();assert time.monotonic()<deadline,'GO deadline'
    if(M/'SOURCE-STOP.json').exists():stop('source completed')
    time.sleep(.0001)
   stop('raw FD seen');wait(confirmed,.05,'guardian disabled confirmation',True)
  else:
   wait(lambda:(M/'GUARDIAN-READY.json').exists()and all(t.get_subscription_count()>=2 for t in targets.values()),10.,'guardian and target')
   g=json.loads((M/'GUARDIAN-READY.json').read_text());guardian_identity=g;next_liveness_check=0;st=Path('/proc',str(g['pid']),'stat').read_text().split();assert st[21]==g['start_ticks']and st[2]!='Z'
   if c.get('source_guard_heartbeat'):
    from onset_guard_heartbeat import Heartbeat
    binary=c['software']['heartbeat_binary'];heartbeat=Heartbeat(binary['path'],binary['sha256'],M/'GUARDIAN-HEARTBEAT.bin',g['pid'],g['start_ticks'])
   pump();guard();assert off();go_at=time.monotonic_ns();write(M/'GO.json',dict(at=go_at));armed=True
   wait(lambda:(M/'GUARDIAN-ARMED.json').exists(),.020,'guardian armed acknowledgement',True)
   ga=json.loads((M/'GUARDIAN-ARMED.json').read_text());assert ga['go_at']==go_at and ga['pid']==g['pid']and 0<=time.monotonic_ns()-ga['at']<5000000
   pump();guard();assert off()
   enabled_axes=(1,)if c['fault']=='startup_A'else(3,)if c['fault']=='startup_C'else(1,3)
   en=request(1,enabled_axes)
   if c['fault'].startswith('startup'):
    wait(lambda:all(i in fc and latest[i]['status']==1 for i in enabled_axes),.05,'startup fault requires observed enable',True)
    guard()
    write(M/'STARTUP-PAUSE.json',dict(at=time.monotonic_ns(),axes=enabled_axes,observed_FC=fc));os.kill(os.getpid(),signal.SIGSTOP)
   wait(lambda:len(fc)==2 and all(latest[i]['status']==1 and states[i][1].phase==2 for i in(1,3))and all(any(v['axis']==q['axis']and v['value']['client_id']==client and v['value']['request_id']==q['id']and v['value']['success']for v in replies)for q in en),.05,'ENABLE acknowledgement',True)
   source_start=time.monotonic_ns()+4000000;due=source_start;previous=None;sequence=0;history=[];last_phase=None;brake_started=None
   # The private broker has its own live epoch; readiness already joins it to
   # the independent recorder. Actual mode also pins it to the admitted epoch.
   native_input=NativeInput(source_start,recorder_identity['epoch'],source)if onset_sensor in ('output81_motion','output81_joint_motion')else None
   policy=Policy(c['policy']['path'],c['policy']['sha256'],source_start*1e-9,None if native_input else baseline[onset_axis],c['direction'],axis=onset_axis,sensor=onset_sensor)
   while True:
    if loop_trace is None:pump(due-250000);guard()
    else:
     loop_trace.loop();loop_trace.invoke(1,pump,due-250000);loop_trace.invoke(2,guard)
    assert not fd,'guardian stopped';now=time.monotonic_ns()
    if now>=due:
     if loop_trace is not None:loop_trace.decision(sequence,due,now)
     if previous is not None:assert now-previous<=4000000,'source gap'
     assert now-due<=1000000,'source absolute schedule late'
     sample=dict(latest[3]);a_sample=dict(latest[1]);witness=a_sample if onset_axis==1 else sample
     native_indices=[]
     trace_policy=loop_trace.enter(4)if loop_trace is not None else None
     if joint_motion:policy.observe(a_sample['ns']*1e-9,a_sample['ns'],a_sample['p'],a_sample['v'])
     if native_input:
      native_indices=native_input.consume(observations,now)
      for index in native_indices:
       value=observations[index]['value'];policy.observe_output(value['rx_steady']*1e-9,value['observation_id'],value['output_position'])
     else:policy.observe(witness['ns']*1e-9,witness['ns'],witness['p'],witness['v'])
     if onset_axis==1 and abs(sample['p']-baseline[3])>=c['onset_witness']['c_travel_reserve']:policy.brake_for_travel_reserve()
     point=policy.at(sequence,now*1e-9)if joint_motion else policy.at(sequence)
     if loop_trace is not None:loop_trace.leave(4,trace_policy)
     phase=('settle','ramp','brake','done')[point.phase]
     if phase!=last_phase:
      marks.append(dict(label=phase,at=now,position=sample['p'],progress=sample['p']-baseline[3],sequence=sequence,reason=point.reason,a_position=a_sample['p'],a_feedback_ns=a_sample['ns']))
      if native_input:marks[-1]['native_indices']=native_indices
      if joint_motion:marks[-1]['A_feedback']=dict(ns=a_sample['ns'],position=a_sample['p'],velocity=a_sample['v'],received_at=a_sample['at'])
      last_phase=phase
      if phase=='brake':brake_started=now
     history.append((now,sample['p'],sample['v'],a_sample['v'],a_sample['p']))
     if point.phase==3:
      tail=[v for v in history if v[0]>=now-100000000];assert len(tail)>30
      outcome=dict(rows=sequence,reason=point.reason,progress=sample['p']-baseline[3],brake_duration=(now-brake_started)*1e-9,tail_position_span=max(v[1]for v in tail)-min(v[1]for v in tail),tail_centered_speed=max(abs(v[2]+50/4095)for v in tail),tail_A_centered_speed=max(abs(v[3]+50/4095)for v in tail))
      if onset_axis==1:
       progress=max(-c['direction']*(v[4]-baseline[1])for v in history)
       outcome.update(onset_axis=1,A_max_directed_progress=progress,A_motion_qualified=point.reason in(1,2)and progress>=4*POSITION_STEP-1e-12,travel_reserve_stop=point.reason==5)
       if native_input:outcome.update(onset_sensor=onset_sensor,A_motion_qualified=point.reason==6)
      assert outcome['rows']<=1792 and outcome['brake_duration']>=.500 and outcome['tail_position_span']<=2*POSITION_STEP and max(outcome['tail_centered_speed'],outcome['tail_A_centered_speed'])<=100/4095+1e-12,('paired response endpoint',outcome)
      break
     sequence+=1;pair=[]
     prepared=outgoing.prepare(point,sequence,node.get_clock().now().to_msg())if loop_trace is None else loop_trace.invoke(5,outgoing.prepare,point,sequence,node.get_clock().now().to_msg())
     try:
      for i,q in prepared:
       publish_started=time.monotonic_ns()
       if loop_trace is None:targets[i].publish(q)
       else:loop_trace.invoke(6,targets[i].publish,q)
       publish_completed=time.monotonic_ns()
       row=dict(axis=i,at=now,due=due,publish_started=publish_started,publish_completed=publish_completed,phase=phase,reason=point.reason,progress=sample['p']-baseline[3],feedback_ns=sample['ns'],feedback_position=sample['p'],feedback_velocity=sample['v'])
       pair.append(row);published.append(row)
       assert publish_completed-due<=1000000,'source publication completed late'
     finally:
      # Preserve even a partial pair on failure, without expanding A's ROS
      # message into a log dictionary between the two publications.
      for row,(_,q) in zip(pair,prepared):
       row['value']=asdict(q)
       # The source knows its own publication time. The independent guardian
       # still consumes every actual target message and enforces stream expiry.
       i=row['axis'];at=row['publish_completed'];first_input.setdefault(i,at);last_input[i]=at
       inputs.append(dict(axis=i,at=at,basis='source_publication'))
       if onset_axis==1:row['A_feedback']=dict(ns=a_sample['ns'],position=a_sample['p'],velocity=a_sample['v'],received_at=a_sample['at'])
       if native_input:row['native_indices']=native_indices
     if previous is not None:assert pair[0]['publish_started']-previous<=4000000,'source publication gap'
     previous=pair[0]['publish_started'];due=source_start+sequence*2000000
    remaining=due-time.monotonic_ns()
    if remaining>250000:
     if loop_trace is None:time.sleep(min(.0001,(remaining-250000)*1e-9))
     else:loop_trace.invoke(3,time.sleep,min(.0001,(remaining-250000)*1e-9))
   stop('finite paired onset and damping hold completed');write(M/'SOURCE-STOP.json',dict(at=stop_at));wait(confirmed,.05,'source disabled confirmation',True)
  disabled_tail(True)
  assert len(fd)==2 and len(fc)==2 and off();passed=True
 except BaseException as e:
  problem=repr(e)
  if role=='guardian':write(M/'GUARDIAN-FAILED.json',dict(at=time.monotonic_ns(),pid=os.getpid(),problem=problem,ready=guard_ready,armed=armed))
  if armed or fc or guard_ready:
   armed=True
   try:
    stop('exception '+problem);recovery_acquisition(problem);emergency_confirmation();disabled_tail(False)
   except BaseException as e2:problem+='; cleanup '+repr(e2)
 finally:
  heartbeat_summary=heartbeat.summary()if heartbeat is not None else None
  if heartbeat is not None:heartbeat.close()
  if policy is not None:policy.close()
  final_off=off()
  if os.sched_getscheduler(0)&~os.SCHED_RESET_ON_FORK!=os.SCHED_OTHER:os.sched_setscheduler(0,os.SCHED_OTHER|os.SCHED_RESET_ON_FORK,os.sched_param(0))
  node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
  write(O/(role+'-CONTROL-CLOSED.json'),dict(at=time.monotonic_ns(),pid=os.getpid(),passed=passed,problem=problem,final_off=final_off,fc=fc,fd=fd,baseline=baseline,latest=latest,tail_witness=tail_witness,config_sha256=digest))
  if acquisition is not None:write(O/'source-ACQUISITION-RECEIVED.json',acquisition.close())
  gc.enable()
  if loop_trace is not None:write(O/(role+'-LOOP-TIMING.json'),loop_trace.report())
  assert not completed and not physical  # owned by the independent recorder
  write(O/(role+'-RECORDS.json'),dict(physical=physical,wire=wire,completed=completed,state_log=state_log,observations=observations,replies=replies,requests=requests,inputs=inputs,published=published,marks=marks,statuses=statuses,legacy=legacy,baseline=baseline,latest=latest,coordination_writes=WRITE_TIMINGS,stop_recovery=stop_recovery.summary()if stop_recovery is not None else None,pump_diagnostics=dict(calls=pump_calls,deadline_yields=pump_deadline_yields,peaks=pump_peaks,recent_slow=list(pump_recent),take_timings=list(take_timings))))
  write(O/(role+'-RESULT.json'),dict(passed=passed,problem=problem,final_off=final_off,fc=fc,fd=fd,source_start=source_start,checks=checks,outcome=outcome,tail_witness=tail_witness,source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),config_sha256=digest,separate_recorder=True,real_hardware=not c['virtual'],full_bilateral_qualification=False,guardian_heartbeat=heartbeat_summary))
 if not passed:raise RuntimeError(problem)
 print(json.dumps(dict(role=role,passed=True,final_off=final_off,outcome=outcome)),flush=True)
if __name__=='__main__':main()
