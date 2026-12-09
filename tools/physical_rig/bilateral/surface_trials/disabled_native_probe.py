"""One finite real disabled native80 interval; no ENABLE, target or register-write API."""
import argparse,hashlib,json,os,time
from pathlib import Path

def ref(path):
 path=Path(path);return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
def write(path,value):
 with Path(path).open('x')as f:json.dump(value,f,allow_nan=False);f.write('\n')

def main(config,out):
 assert os.environ.get('ROS_DOMAIN_ID','0')=='0'and not os.environ.get('LD_PRELOAD')
 assert config['axes'] in ([3],[1,3])and config['duration']==2.1
 for item in config['core']:
  p=Path('/proc',str(item['pid']));stat=p.joinpath('stat').read_text().rsplit(')',1)[1].split()
  assert stat[0]!='Z'and int(stat[19])==int(item['start_ticks'])
  assert p.joinpath('cmdline').read_bytes().split(b'\0')[:-1]==[v.encode()for v in item['args']]
  assert ref(p/'exe')['sha256']==item['program_sha256']
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import QoSProfile,ReliabilityPolicy
 from rosidl_runtime_py.convert import message_to_ordereddict
 from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,MotorPositionObservation
 from can_bus.msg import Frame,TxFrame,Status
 rclpy.init();node=Node('disabled_native_probe178',enable_rosout=False,start_parameter_services=False)
 rows=[];states={};responses={};observations={a:[]for a in config['axes']};wire_counts={a:0 for a in(1,2,3)};latest_rx={};bus=[];subs=[];pubs={};requests=[];checkpoints=[];faults=[];monitor=False;seq=0;error=None;armed=[]
 reliable=QoSProfile(depth=8192,reliability=ReliabilityPolicy.RELIABLE);best=QoSProfile(depth=8192,reliability=ReliabilityPolicy.BEST_EFFORT)
 def emit(kind,a,msg):rows.append(dict(kind=kind,axis=a,host_ns=time.monotonic_ns(),value=message_to_ordereddict(msg)))
 def fail(reason):
  if reason not in faults:faults.append(reason)
 def state(a,v):
  states[a]=v;emit('state',a,v)
  if monitor and(v.status!=0 or v.phase!=0 or v.host_fault or v.device_fault or v.target_active or v.task_active or v.active_source or v.control_owner or v.simulated or not v.feedback_fresh or not v.absolute_position_valid or not 0<=v.feedback_age<.02):fail('invalid disabled state axis'+str(a))
 def reply(a,v):responses[(a,v.request_id)]=v;emit('reply',a,v)
 def observed(a,v):
  observations[a].append(v);emit('disabled_observation',a,v)
  if monitor and(not v.valid or v.source_id!=config['source']or v.session_locked):fail('invalid native observation axis'+str(a))
 def wire(kind,v):
  emit(kind,0,v);f=v.frame if kind=='submission'else v;data=list(f.data)
  if kind=='wire_tx'and monitor:
   allowed=f.can_id==2047 and len(data)==8 and data[0]in(1,2,3)and data[1]==0 and ((data[2]==204 and data[3:]==[0]*5)or(data[2:4]==[51,80]and data[0]in config['axes']and data[4:]==[0]*4))
   if not allowed:fail('unexpected TX during disabled probe')
  if kind=='wire_rx'and f.can_id==0 and len(data)==8 and data[0]&15 in(1,2,3)and not(data[1]==0 and data[2]in(51,85,170)):
   a=data[0]&15;t=f.received_steady;wire_counts[a]+=1
   if monitor and data[0]>>4!=0:fail('non-disabled compact RX axis'+str(a))
   if monitor and a in latest_rx and t-latest_rx[a]>=20_000_000:fail('compact feedback gap >=20ms axis'+str(a))
   latest_rx[a]=t
 def status(v):
  bus.append(v);emit('bus',0,v)
  if monitor and(v.epoch!=config['epoch']or not v.ready or not v.endpoint_ready or v.backend!='serial'or v.error or v.group_faults or v.client_errors or v.maintenance_owner or v.observer_dropped):fail('broker health/epoch changed')
 for a in(1,2,3):
  prefix=f'/motor_{a}/';subs.append(node.create_subscription(MotorState,prefix+'state',lambda v,a=a:state(a,v),best))
  if a in config['axes']:
   pubs[a]=node.create_publisher(MotorRequest,prefix+'control',reliable)
   subs.append(node.create_subscription(MotorReply,prefix+'control_result',lambda v,a=a:reply(a,v),reliable))
   subs.append(node.create_subscription(MotorPositionObservation,prefix+'disabled_position_observation',lambda v,a=a:observed(a,v),best))
 for topic,kind,typ in [('rx','wire_rx',Frame),('tx_observed','wire_tx',Frame),('tx','submission',TxFrame)]:subs.append(node.create_subscription(typ,'/can/main/'+topic,lambda v,k=kind:wire(k,v),reliable))
 subs.append(node.create_subscription(Status,'/can/main/status',status,reliable))
 def spin_until(condition,seconds,guard=True):
  deadline=time.monotonic()+seconds
  while not condition():
   if guard and faults:raise RuntimeError(faults)
   assert time.monotonic()<deadline,'Probe observation deadline'
   rclpy.spin_once(node,timeout_sec=.001)
 def spin_for(seconds,guard=True):
  end=time.monotonic()+seconds;spin_until(lambda:time.monotonic()>=end,seconds+1.,guard)
 def request(a,operation,duration,guard=True):
  nonlocal seq
  seq+=1;v=MotorRequest(client_id=config['source'],request_id=seq,valid_for=.05,kind=12,operation=operation,duration=duration,addresses=[80]);v.header.stamp=node.get_clock().now().to_msg()
  row=dict(axis=a,sent=time.monotonic(),value=message_to_ordereddict(v));requests.append(row);pubs[a].publish(v)
  spin_until(lambda:(a,seq)in responses,1.,guard);r=responses[(a,seq)];row.update(reply_received=time.monotonic(),success=r.success,message=r.message)
  return r
 def checkpoint(name):checkpoints.append(dict(name=name,time=time.monotonic(),counts={str(a):len(v)for a,v in observations.items()}))
 try:
  spin_until(lambda:len(states)==3 and bus and all(v>=100 for v in wire_counts.values())and all(p.get_subscription_count()for p in pubs.values()),8.)
  assert bus[-1].epoch==config['epoch']and bus[-1].backend=='serial'and bus[-1].ready and not bus[-1].client_errors
  assert dict(zip(bus[-1].client_names,bus[-1].client_tokens))==config['tokens']
  assert all(s.ready and s.status==s.phase==0 and s.feedback_fresh and s.absolute_position_valid and not(s.target_active or s.active_source or s.host_fault or s.device_fault)for s in states.values())
  monitor=True;spin_for(.1);checkpoint('fresh_disabled_before')
  for a in config['axes']:
   r=request(a,1,config['duration']);assert r.success,r.message;armed.append(a)
  checkpoint('armed');spin_for(2.18);checkpoint('finite_intervals_expired')
  counts=[len(observations[a])for a in config['axes']];assert min(counts)>=150
  spin_for(.1);assert counts==[len(observations[a])for a in config['axes']];checkpoint('finished_disabled')
 except BaseException as e:
  error=repr(e)
  for a in armed:
   try:request(a,2,0.,guard=False)
   except BaseException as cancel:faults.append('cancel: '+repr(cancel))
  # Every accepted read interval is intrinsically finite even if CANCEL fails.
  spin_for(2.2,guard=False);checkpoint('failed_interval_final_tail')
 finally:
  node.destroy_node();rclpy.shutdown()
  with(out/'records.jsonl').open('x')as f:
   for row in rows:f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
  write(out/'RESULT.json',dict(completed=error is None,error=error,faults=faults,source=ref(__file__),configuration=config,requests=requests,checkpoints=checkpoints,records=ref(out/'records.jsonl'),no_enable_or_target_api=True,no_direct_register_write=True,scope='Actual all-disabled finite native80 read only. Independent raw timing/lineage audit required.'))
 print(json.dumps(dict(completed=error is None,error=error,faults=faults,observations={str(a):len(v)for a,v in observations.items()})),flush=True)
 return int(error is not None)

if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--config',required=True);parser.add_argument('--output',required=True);args=parser.parse_args();out=Path(args.output);out.mkdir();raise SystemExit(main(json.loads(Path(args.config).read_text()),out))
