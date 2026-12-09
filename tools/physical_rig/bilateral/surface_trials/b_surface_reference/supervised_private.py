"""B governor owner/independent monitor; physical execution needs reviewed binding."""
from pathlib import Path
import gc,hashlib,json,os,signal,subprocess,sys,time
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,MotorSetpoint
from can_bus.msg import Frame,Status
from std_srvs.srv import Trigger
sys.path.insert(0,'/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials')
sys.path.insert(0,str(Path(__file__).resolve().parent))
from bilateral_broker_heartbeat import PumpHeartbeat
from root_disabled_stop import drain_frames
sys.path.insert(0,str(Path(__file__).resolve().parent))
from terminal_acceptance import normal_terminal


def require(ok,why):
 if not ok:raise RuntimeError(why)

def decode(m):
 d=bytes(m.data)
 require(m.can_id==0 and len(d)==m.length==8 and not any([m.channel,m.fd,m.brs,m.extended,m.rtr,m.error]),'Raw frame envelope')
 a=d[0]&15;require(a in (1,2,3),'Raw axis')
 if d[0]in(1,2,3)and d[1]==0 and d[2]in(51,85,170):return None
 require(m.received_steady>0 and d[0]>>4 in(0,1),'Raw status/timestamp')
 return dict(axis=a,ns=m.received_steady,time=m.received_steady*1e-9,status=d[0]>>4,p=((d[1]<<8)|d[2])*25/65535-12.5,v=((d[3]<<4)|(d[4]>>4))*100/4095-50.,effort=(((d[4]&15)<<8)|d[5])*20/4095-10.,temperature=max(d[6:]),hex=d.hex())

def delta(p,q):
 period=25+25/65535;d=p-q
 return d-period if d>period/2 else d+period if d<-period/2 else d

def reply_record(message, received_at, graph_publishers):
 return dict(at=received_at,client=message.client_id,request_id=message.request_id,kind=message.kind,success=message.success,message=message.message,stamp_sec=message.header.stamp.sec,stamp_ns=message.header.stamp.nanosec,publication_age=time.time()-(message.header.stamp.sec+message.header.stamp.nanosec*1e-9),graph_publishers=graph_publishers)

class Observer:
 def __init__(self,c,role):
  self.c,self.role=c,role;self.node=rclpy.create_node('b_transport_'+role+'_'+str(os.getpid()),enable_rosout=False,start_parameter_services=False)
  self.raw={};self.states={};self.bus=None;self.bus_at=0.;self.error=None;self.rows=[];self.targets=[];self.controls=[];self.replies={};self.phase='disabled';self.fence=None;self.tail=None;self.last={};self.neutral=None
  self.reply_observations=[];self.enable_gate=[];self.gate_completed=False;self.capability_probe=None;self.validation_failure=None;self.role=role
  self.hb=PumpHeartbeat(self.node,'/can/main',c['epoch'],role);self.stop=self.node.create_client(Trigger,'/can/main/emergency_stop');self.subs=[];q=QoSProfile(depth=8192,reliability=ReliabilityPolicy.BEST_EFFORT)
  def rx(m):
   try:
    if m.can_id!=0:return
    x=decode(m)
    if x is None:return
    x['observed_at']=time.monotonic();a=x['axis'];old=self.raw.get(a);require(old is None or x['ns']>old['ns'],'Raw counter regression');self.raw[a]=x;self.rows.append(x);require(len(self.rows)<=80000,'Bounded raw storage')
    require(abs(x['v'])<=.5 and abs(x['effort'])<=.8 and x['temperature']<50,'Native velocity/effort/temperature')
    require(abs(delta(x['p'],c['native'][str(a)]))<=(.40 if a==2 else .02),'Native full travel')
    if a!=2:require(x['status']==0,'A/C raw enabled')
    if a==2:
     absolute=c['absolute']['2']+delta(x['p'],c['native']['2']);require(absolute-25/65535>=-334.6834718193886-.05 and absolute+25/65535<=-328.99126610741183-.15 and (absolute>=-334.6834718193886+.15 or abs(x['v'])<=.2),'B physical near-face speed/penetration')
    if self.phase=='disabled':require(x['status']==0,'Unexpected pre-arm enable')
    if self.fence and x['time']>=self.fence:
     if x['status']!=0:self.tail=None;self.last={}
     elif len(self.raw)==3 and all(v['status']==0 and v['time']>=self.fence for v in self.raw.values()):
      if self.tail is None:self.tail=max(v['time']for v in self.raw.values());self.last={}
      if a in self.last:require(x['time']-self.last[a]<=.02,'Disabled raw tail gap')
      self.last[a]=x['time']
   except BaseException as e:
    if self.error is None:self.error=str(e)
  self.rx=rx;self.raw_sub=self.node.create_subscription(Frame,'/can/main/rx',rx,q);self.subs.append(self.raw_sub)
  for a in(1,2,3):self.subs.append(self.node.create_subscription(MotorState,f'/motor_{a}/state',lambda m,a=a:self.states.__setitem__(a,(m,time.monotonic())),QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)))
  def status(m):self.bus=m;self.bus_at=time.monotonic()
  self.subs.append(self.node.create_subscription(Status,'/can/main/status',status,10))
  def target(m):
   try:
    age=time.time()-(m.header.stamp.sec+m.header.stamp.nanosec*1e-9);require(-.001<=age<.020,'B target publication age')
    require(m.client_id==c['source_id'] and m.target.kp==0 and m.target.position==m.target.velocity==0,'Unexpected B source/P/V')
    require(int(m.target.kd*4095/5)==819 and 1990<=int((m.target.torque+10)*4095/20)<=2106,'B native gain/FF')
    require(not self.targets or m.sequence==self.targets[-1]['sequence']+1,'B source sequence gap')
    self.targets.append(dict(at=time.monotonic(),publication_age=age,sequence=m.sequence,kd=m.target.kd,torque=m.target.torque))
   except BaseException as e:
    if self.error is None:self.error=str(e)
  self.target_callback=target;self.target_sub=self.node.create_subscription(MotorSetpoint,'/motor_2/target',target,32);self.subs.append(self.target_sub)
  self.control_callback=self.accept_control
  self.control_sub=self.node.create_subscription(MotorRequest,'/motor_2/control',self.control_callback,10);self.subs.append(self.control_sub)
  self.pub=self.node.create_publisher(MotorRequest,'/motor_2/control',10)
  def reply(m):
   # Target acknowledgments are not part of the owner operation handshake.
   if m.client_id!=c['source_id'] or m.kind==MotorRequest.TARGET:return
   now=time.monotonic();key=(m.client_id,m.request_id)
   self.reply_observations.append(reply_record(m,now,self.node.count_publishers('/motor_2/control_result')))
   self.replies[key]=m
  self.reply_sub=self.node.create_subscription(MotorReply,'/motor_2/control_result',reply,10);self.subs.append(self.reply_sub)
 def accept_control(self,m):
  if m.client_id==self.c['source_id']and m.request_id==2**62 and m.kind==MotorRequest.OPERATION and m.operation==MotorRequest.NEUTRAL:self.neutral=time.monotonic()
  self.controls.append(dict(at=time.monotonic(),source=m.client_id,request=m.request_id,kind=m.kind,operation=m.operation))
 def validate_fields(self,scope,axis,conditions,observed,static_and_fault_checks_passed=False):
  invalid=[k for k,v in conditions.items()if not v]
  if invalid:
   self.validation_failure=dict(at=time.monotonic(),scope=scope,axis=axis,fields=invalid,observed=observed,static_and_fault_checks_passed=static_and_fault_checks_passed)
   raise RuntimeError(scope)
 def validate_state_identities(self):
  for a,(s,at)in self.states.items():
   self.validate_fields('State static identity',a,dict(simulated=s.simulated==(not self.c.get('physical',False)),motor_id=s.motor_id==a,mode=s.mode==1),dict(simulated=s.simulated,motor_id=s.motor_id,mode=s.mode))
   self.validate_fields('State fault',a,dict(host_fault=not s.host_fault,device_fault=not s.device_fault),dict(host_fault=s.host_fault,device_fault=s.device_fault))
   if a!=2:self.validate_fields('Peer activity',a,dict(status=s.status==0,target_active=not s.target_active,active_source=not s.active_source),dict(status=s.status,target_active=s.target_active,active_source=s.active_source))
 def pump(self):
  self.hb.pulse()
  for _ in range(3):rclpy.spin_once(self.node,timeout_sec=0.)
  drain_frames(self.raw_sub,self.rx)
  drain_frames(self.target_sub,self.target_callback)
  drain_frames(self.control_sub,self.control_callback)
 def ready(self):
  now=time.monotonic();b=self.bus
  if not(b and len(self.raw)==len(self.states)==3 and self.stop.service_is_ready()):return False
  if not 0<=now-self.bus_at<.1:return False
  if not all(0<=now-x['time']<.02 for x in self.raw.values())or not all(0<=now-at<.1 for s,at in self.states.values()):return False
  self.validate_fields('Broker identity',None,dict(epoch=b.epoch==self.c['epoch'],backend=b.backend==('serial'if self.c.get('physical')else'virtual'),port=not self.c.get('physical')or b.port==self.c['expected_port']),dict(epoch=b.epoch,backend=b.backend,port=b.port))
  self.validate_fields('Broker fault',None,dict(group_faults=not b.group_faults,client_faults=not any(b.client_faults)),dict(group_faults=list(b.group_faults),client_faults=list(b.client_faults)))
  self.validate_state_identities()
  self.validate_fields('Broker readiness',None,dict(ready=b.ready,endpoint_ready=b.endpoint_ready),dict(ready=b.ready,endpoint_ready=b.endpoint_ready),True)
  return True
 def check(self):
  now=time.monotonic();require(self.error is None,self.error);require(self.ready(),'Current raw/state coverage: '+repr(dict(raw={a:now-v['time']for a,v in self.raw.items()},state={a:now-t for a,(s,t)in self.states.items()})));require(now-self.bus_at<.1,'Broker stale')
  if self.targets:require(now-self.targets[-1]['at']<.020,'B source target stream stale')
  # ready() first validates every axis's static identity and fault flags.
  for a,(s,at)in self.states.items():
   self.validate_fields('State readiness/validity',a,dict(ready=s.ready,absolute_position_valid=s.absolute_position_valid),dict(ready=s.ready,absolute_position_valid=s.absolute_position_valid),True)
 def stop_proof(self,why):
  if self.fence is None:self.fence=time.monotonic();self.phase='stopping'
  f=self.stop.call_async(Trigger.Request());deadline=self.fence+3.;off_by=self.fence+.5
  # FD is submitted first. Retire only this workflow's verified suspended DDS
  # source, before its unread SHM queues can obstruct fault observations.
  retirement=[];identity=Path(self.c['output'])/'owner/source.PID.json'
  if identity.exists():
   item=json.loads(identity.read_text());proc=Path('/proc',str(item['pid']))
   try:
    st=(proc/'stat').read_text().rsplit(') ',1)[1].split();actual=(proc/'cmdline').read_bytes().split(b'\0')[:-1]
    if st[0]in('T','t'):
     require(st[19]==item['start_ticks']and actual==[v.encode()for v in item['command']]and item['command'][0]==self.c['source_binary'],'Suspended source identity')
     os.kill(item['pid'],signal.SIGKILL);retirement.append(dict(pid=item['pid'],start_ticks=item['start_ticks'],signal=int(signal.SIGKILL),after_STOP_request=True,at=time.monotonic()))
   except (FileNotFoundError,ProcessLookupError):pass
  while time.monotonic()<deadline:
   self.pump();now=time.monotonic()
   if now>=off_by and self.tail is None:raise RuntimeError('Initial native STOP proof over500ms')
   if self.tail is not None and len(self.last)==3 and min(self.last.values())-self.tail>=2.:
    require(f.done()and f.result().success,'STOP service reply')
    require(all(now-v['time']<.02 for v in self.raw.values()),'Final disabled freshness')
    tail_end=min(self.last.values());last_B=[v for v in self.rows if v['axis']==2 and tail_end-.5<=v['time']<=tail_end]
    span=max(v['p']for v in last_B)-min(v['p']for v in last_B)
    covered=len(last_B)>=2 and last_B[0]['time']-(tail_end-.5)<.020 and tail_end-last_B[-1]['time']<.020 and all(b['time']-a['time']<=.020 for a,b in zip(last_B,last_B[1:]))
    settled=covered and span<=2*25/65535+1e-12
    return dict(suspended_source_retirement=retirement,observed_settled=settled,final_half_second_B_span=span,final_half_second_samples=len(last_B),final_half_second_covered=covered,passed=True,reason=why,fence=self.fence,tail_started=self.tail,tail_finished=min(self.last.values()),duration=min(self.last.values())-self.tail,sealed=time.monotonic(),raw_axes={a:dict(v) for a,v in self.raw.items()},recorded_violation=self.error)
   time.sleep(.0002)
  raise RuntimeError('Native2sSTOP proof timeout')
 def close(self):self.hb.close();self.node.destroy_node()

def emit(kind,**kw):print(json.dumps(dict(type=kind,at=time.monotonic(),**kw)),flush=True)

def run(role,c):
 out=Path(c['output'])/role;out.mkdir(parents=True);o=Observer(c,role);boot=time.monotonic();children=[];events=[];problem=None;proof=None;result={};source_done=None;source_proc=None;monitor=None;bufs={};gc.disable()
 def receive(p):
  try:data=os.read(p.stdout.fileno(),65536).decode()
  except BlockingIOError:return []
  buffer=bufs.get(p.pid,'')+data;lines=buffer.split('\n');bufs[p.pid]=lines.pop();rows=[json.loads(l)for l in lines if l];events.extend(rows);return rows
 def spawn(cmd,name):
  p=subprocess.Popen(['taskset','-c',str(15 if name=='source'else 12),*cmd],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=(out/(name+'.stderr')).open('x'),text=True,bufsize=1);os.set_blocking(p.stdout.fileno(),False);children.append(p);(out/(name+'.PID.json')).write_text(json.dumps(dict(pid=p.pid,command=cmd,start_ticks=Path('/proc',str(p.pid),'stat').read_text().rsplit(') ',1)[1].split()[19])));return p
 def send(p,line):p.stdin.write(line+'\n');p.stdin.flush()
 def until(condition,deadline):
  while True:
   o.pump()
   if condition():return
   require(time.monotonic()<deadline,'Fixed startup deadline');time.sleep(.0002)
 try:
  until(o.ready,boot+10.);o.check();emit('READY',role=role)
  if role=='monitor':
   os.set_blocking(sys.stdin.fileno(),False);input_buffer='';armed_at=None
   while time.monotonic()<boot+65.:
    o.pump()
    if o.neutral is not None:break
    o.check();now=time.monotonic()
    try:data=os.read(sys.stdin.fileno(),1024).decode()
    except BlockingIOError:data=None
    if data=='':raise RuntimeError('Owner input EOF')
    if data:input_buffer+=data
    if '\n'in input_buffer:
     command,input_buffer=input_buffer.split('\n',1)
     if command=='ARM':require(armed_at is None,'Repeated ARM');armed_at=now;o.phase='armed';emit('ARMED')
     elif command=='STOP':break
     else:raise RuntimeError('Unknown monitor command')
    if o.neutral is not None:break
    if armed_at is not None:require(now-armed_at<31.2,'Monitor finite source ceiling')
    time.sleep(.0002)
   else:raise RuntimeError('Monitor total deadline')
  else:
   monitor=spawn([sys.executable,'-B',__file__,'monitor',c['config_path']],'monitor');mon=[]
   def mon_ready():mon.extend(receive(monitor));return any(x['type']=='READY'for x in mon)
   until(mon_ready,time.monotonic()+10.)
   source_cmd=[c['source_binary'],'--plan',c['plan'],'--client',c['source_id'],'--commands',str(out/'source-commands.jsonl'),'--summary',str(out/'source-summary.json'),'--guard-token',c['token'],'--guard-epoch',str(c['epoch']),'--entry-native',str(c['native']['2']),'--entry-absolute',str(c['absolute']['2']),'--topic-prefix','',('--physical-root'if c.get('physical')else'--private-root'),'1','--ready-timeout','10','--arm-timeout','2']
   source_proc=spawn(source_cmd,'source');sr=[]
   def source_ready():
    mon.extend(receive(monitor));require(not any(x['type']=='DONE'for x in mon),'Monitor terminated before source READY')
    sr.extend(receive(source_proc));require(source_proc.poll()is None or any(x['type']=='READY'for x in sr),'Source ended before READY');return any(x['type']=='READY'for x in sr)
   until(source_ready,time.monotonic()+10.)
   key=(c['source_id'],2**61)
   probe=MotorRequest(client_id=c['source_id'],request_id=2**61,kind=MotorRequest.CAPABILITIES,valid_for=.05)
   probe.header.stamp=o.node.get_clock().now().to_msg();sent=time.monotonic();o.pub.publish(probe)
   def probed():
    o.check()
    if key not in o.replies:return False
    r=o.replies[key];require(r.success and r.kind==MotorRequest.CAPABILITIES,'Capability reply identity/result');return True
   until(probed,sent+1.)
   o.capability_probe=dict(sent=sent,received=time.monotonic(),request_id=2**61,request_kind=MotorRequest.CAPABILITIES,success=True,active_output=False)
   emit('CAPABILITY_RECEIPT_READY',**o.capability_probe)
   send(monitor,'ARM');o.phase='armed'
   def mon_armed():mon.extend(receive(monitor));return any(x['type']=='ARMED'for x in mon)
   until(mon_armed,time.monotonic()+.2);o.check()
   msg=MotorRequest(client_id=c['source_id'],request_id=2**61+1,kind=MotorRequest.OPERATION,operation=MotorRequest.ENABLE,valid_for=.05);msg.header.stamp=o.node.get_clock().now().to_msg();o.pub.publish(msg)
   def enabled():
    key=(c['source_id'],2**61+1)
    o.enable_gate.append(dict(at=time.monotonic(),reply_present=key in o.replies,reply_success=o.replies[key].success if key in o.replies else None,raw_status=o.raw[2]['status'],raw_ns=o.raw[2]['ns'],reply_graph_publishers=o.node.count_publishers('/motor_2/control_result'),control_matching=o.pub.get_subscription_count()))
    if key in o.replies:require(o.replies[key].success and o.replies[key].kind==MotorRequest.OPERATION,'B enable reply rejected or wrong kind')
    return key in o.replies and o.raw[2]['status']==1
   until(enabled,time.monotonic()+.1);o.gate_completed=True;emit('ENABLE_GATE_COMPLETE')
   send(source_proc,'ARM');armed=time.monotonic()
   def prepared():sr.extend(receive(source_proc));o.check();return len(o.targets)>=3 and any(x['type']=='ARMED'for x in sr)
   until(prepared,armed+.1);send(source_proc,'GO');go_sent=time.monotonic();emit('GO_SENT',source_pid=source_proc.pid,monitor_pid=monitor.pid)
   while time.monotonic()<go_sent+30.2:
    o.pump();sr.extend(receive(source_proc));mon.extend(receive(monitor))
    if o.neutral is not None:break
    if source_proc.poll()is not None:break
    o.check();time.sleep(.0002)
   else:raise RuntimeError('B source finite30s deadline')
  proof=o.stop_proof('source_withdrawal_or_terminal')
 except BaseException as e:
  problem=repr(e)
  try:proof=o.stop_proof(problem)
  except BaseException as stop_error:result['stop_error']=repr(stop_error)
 finally:
  if role=='owner':
   if source_proc is not None and source_proc.poll()is None:
    try:send(source_proc,'ABORT')
    except (BrokenPipeError,ValueError):pass
   if monitor is not None and monitor.poll()is None:
    try:send(monitor,'STOP')
    except (BrokenPipeError,ValueError):pass
   end=min(time.monotonic()+1.2,boot+65.)
   while any(p.poll()is None for p in children)and time.monotonic()<end:
    o.pump()
    for p in children:receive(p)
    time.sleep(.0002)
  retired=[]
  for p in children:
   forced=p.poll()is None
   if forced:p.terminate()
   try:p.wait(timeout=1)
   except subprocess.TimeoutExpired:p.kill();p.wait(timeout=1)
   retired.append(dict(pid=p.pid,returncode=p.returncode,forced=forced))
  source_summary=out/'source-summary.json'
  if source_summary.exists():
   try:source_done=json.loads(source_summary.read_text())
   except json.JSONDecodeError:result['source_summary_error']='Producer terminated before complete summary; no protocol qualification'
  mon_result=Path(c['output'])/'monitor/RESULT.json'
  mon_result=Path(c['output'])/'monitor/RESULT.json'
  terminal_evidence=dict(accepted=False,reason='Only owner qualifies the joint normal lifecycle')
  if role=='owner':
   peer=json.loads(mon_result.read_text())if mon_result.exists()else None
   own=dict(role=role,problem=problem,raw_violation=o.error,stop=proof,controls=o.controls,validation_failure=o.validation_failure)
   withdrawal=None;command_log=out/'source-commands.jsonl'
   if source_done and command_log.exists():
    try:withdrawal=json.loads(command_log.read_text().splitlines()[-1])
    except (ValueError,IndexError):pass
   terminal_evidence=normal_terminal(own,peer,source_done,withdrawal,c['source_id'])
  result.update(validation_failure=o.validation_failure,normal_terminal=terminal_evidence,capability_probe=o.capability_probe,enable_gate_completed=o.gate_completed,enable_gate=o.enable_gate,reply_observations=o.reply_observations,state_snapshot={str(a):dict(status=v.status,phase=v.phase,active_source=v.active_source,control_owner=v.control_owner,task_active=v.task_active,ready=v.ready,position=v.position,native_position=v.native_position)for a,(v,t)in o.states.items()},role=role,problem=problem,stop=proof,raw_violation=o.error,started=boot,finished=time.monotonic(),source=source_done,children=retired,events=events,targets=o.targets,controls=o.controls,heartbeat=o.hb.report(),full_protocol_complete=(role=='owner'and terminal_evidence['accepted']and o.error is None and bool(proof)and source_done is not None and source_done['success']and source_done['reason']=='surface_reference_complete'and proof['observed_settled']and mon_result.exists()and bool(json.loads(mon_result.read_text())['stop'])and json.loads(mon_result.read_text())['stop']['observed_settled']and json.loads(mon_result.read_text())['raw_violation']is None and all(v['returncode']==0 and not v['forced']for v in retired)),hardware_admission=c['hardware_admission'])
  with(out/'raw.jsonl').open('x')as f:
   for x in o.rows:f.write(json.dumps(x)+'\n')
  o.close();gc.enable();(out/'RESULT.json').write_text(json.dumps(result,indent=2));emit('DONE',role=role,problem=problem,stop_passed=bool(proof),full_protocol_complete=result['full_protocol_complete'])
 return result

if __name__=='__main__':
 role,path=sys.argv[1:];require(role in('owner','monitor'),'Role');c=json.loads(Path(path).read_text());c['config_path']=path
 physical=c.get('physical',False)
 require((not physical and os.environ.get('ROS_DOMAIN_ID')=='209'and os.environ.get('ROS_LOCALHOST_ONLY')=='1'and c['hardware_admission']is False)or(physical and os.environ.get('ROS_DOMAIN_ID')=='0'and os.environ.get('ROS_LOCALHOST_ONLY')=='0'and c['hardware_admission']is True),'Explicit execution domain/admission')
 if physical:
  require(c['expected_port']=='/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00','Physical port')
  for binding in c['reviewed_files']:
   require(hashlib.sha256(Path(binding['path']).read_bytes()).hexdigest()==binding['sha256'],'Physical reviewed binding changed')
 require(hashlib.sha256(Path(c['source_binary']).read_bytes()).hexdigest()==c['source_sha256'],'Source identity')
 rclpy.init();result=run(role,c);rclpy.shutdown();sys.exit(0 if result['stop']and not result['raw_violation']and (role=='monitor'or result['full_protocol_complete'])else 1)
