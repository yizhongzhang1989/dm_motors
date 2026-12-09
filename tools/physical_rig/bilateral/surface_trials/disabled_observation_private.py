"""Finite private ROS protocol test. No physical namespace or backend permitted."""
import argparse,json,os,signal,subprocess,time,hashlib
from pathlib import Path

def ref(p):
 p=Path(p);return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def write(p,d):
 with Path(p).open('x')as f:json.dump(d,f,allow_nan=False);f.write('\n')
def run(c,out):
 assert os.environ.get('ROS_DOMAIN_ID')=='217'and os.environ.get('ROS_LOCALHOST_ONLY')=='1'and not os.environ.get('LD_PRELOAD')
 assert c['namespace'].startswith('/disabled_obs177_')and c['bus']==c['namespace']+'/can/main'
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import QoSProfile,ReliabilityPolicy
 from rosidl_runtime_py.convert import message_to_ordereddict
 from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,MotorPositionObservation,MotorSetpoint,MotorTarget
 from can_bus.msg import Frame,TxFrame,Status
 import yaml
 rclpy.init();node=Node('readonly_probe',namespace=c['namespace']);children={};logs=[];records=[];states={};responses=[];observations={a:[]for a in(1,3)};native={a:[]for a in(1,3)};pubs={};subs=[];requests=[];checkpoints=[];fault=None;seq=0;busstate=[]
 def emit(kind,axis,value):records.append(dict(kind=kind,axis=axis,host_ns=time.monotonic_ns(),value=message_to_ordereddict(value)))
 def gotstate(a,v):states[a]=v;emit('state',a,v)
 def gotreply(a,v):responses.append((a,v));emit('reply',a,v)
 def gotobs(a,v,table,kind):table[a].append(v);emit(kind,a,v)
 reliable=QoSProfile(depth=8192,reliability=ReliabilityPolicy.RELIABLE);best=QoSProfile(depth=4096,reliability=ReliabilityPolicy.BEST_EFFORT)
 for a in(1,2,3):
  prefix=c['namespace']+f'/motor_{a}/';subs.append(node.create_subscription(MotorState,prefix+'state',lambda v,a=a:gotstate(a,v),best));subs.append(node.create_subscription(MotorReply,prefix+'control_result',lambda v,a=a:gotreply(a,v),reliable));pubs[a]=node.create_publisher(MotorRequest,prefix+'control',reliable)
  if a in(1,3):
   subs.append(node.create_subscription(MotorPositionObservation,prefix+'disabled_position_observation',lambda v,a=a:gotobs(a,v,observations,'disabled_observation'),best));subs.append(node.create_subscription(MotorPositionObservation,prefix+'position_observation',lambda v,a=a:gotobs(a,v,native,'active_observation'),best))
 for topic,kind,typ in[('rx','wire_rx',Frame),('tx_observed','wire_tx',Frame),('tx','submission',TxFrame)]:subs.append(node.create_subscription(typ,c['bus']+'/'+topic,lambda v,k=kind:emit(k,0,v),reliable))
 subs.append(node.create_subscription(Status,c['bus']+'/status',lambda v:(busstate.append(v),emit('bus',0,v)),reliable))
 targets={a:node.create_publisher(MotorSetpoint,c['namespace']+f'/motor_{a}/target',1)for a in(1,3)}
 def spin_until(condition,timeout=2.):
  end=time.monotonic()+timeout
  while not condition():
   assert time.monotonic()<end,'Private condition timeout'
   assert all(p.poll()is None for p in children.values()),'Private child exited'
   rclpy.spin_once(node,timeout_sec=.001)
 def spin_for(duration):
  end=time.monotonic()+duration;spin_until(lambda:time.monotonic()>=end,duration+1.)
 def request(a,kind=12,operation=1,duration=.1,expect=True,client='reader177',**extra):
  nonlocal seq
  seq+=1;msg=MotorRequest(client_id=client,request_id=seq,valid_for=.05,kind=kind,operation=operation,duration=duration)
  if kind==12:msg.addresses=[80]
  for k,v in extra.items():setattr(msg,k,v)
  msg.header.stamp=node.get_clock().now().to_msg();sent=time.monotonic();requests.append(dict(axis=a,sent=sent,value=message_to_ordereddict(msg),expected_success=expect));pubs[a].publish(msg)
  spin_until(lambda:any(aa==a and v.client_id==client and v.request_id==seq for aa,v in responses))
  reply=next(v for aa,v in responses if aa==a and v.client_id==client and v.request_id==seq);assert reply.success==expect,(a,kind,operation,reply.message);requests[-1]['reply_received']=time.monotonic();return msg
 def valid(a):return [v for v in observations[a]if v.valid]
 def checkpoint(name):checkpoints.append(dict(name=name,time=time.monotonic(),counts={str(a):len(valid(a))for a in(1,3)},states={str(a):dict(phase=s.phase,status=s.status,target=s.target_active,source=s.active_source)for a,s in states.items()}))
 try:
  for job in c['jobs']:
   assert ref(job['binary']['path'])==job['binary']and ref(job['parameters']['path'])==job['parameters'];pars=next(iter(yaml.safe_load(Path(job['parameters']['path']).read_text()).values()))['ros__parameters']
   if job['name']=='broker':assert pars['backend']=='sim'and pars['port']==''
   else:assert pars['can_bus_namespace']==c['bus']
   assert job['command'][0]==job['binary']['path']and '__ns:='+job['namespace']in job['command']and job['namespace'].startswith(c['namespace'])
   log=(out/(job['name']+'.log')).open('xb');logs.append(log);p=subprocess.Popen(job['command'],stdin=subprocess.PIPE,stdout=log,stderr=log,start_new_session=True);children[job['name']]=p
   write(out/(job['name']+'-OWNED.json'),dict(pid=p.pid,start_ticks=int(Path('/proc',str(p.pid),'stat').read_text().rsplit(')',1)[1].split()[19]),command=job['command'],domain=217))
  spin_until(lambda:len(states)==3 and busstate and all(s.ready and s.simulated and s.phase==s.status==0 and s.feedback_fresh and s.activity_available for s in states.values()),15.)
  assert all(s.motor_id==a for a,s in states.items())and busstate[-1].backend=='sim'and not busstate[-1].port
  spin_until(lambda:all(p.get_subscription_count()for p in pubs.values()));spin_for(.1);checkpoint('idle_no_spontaneous_reads');assert all(not v for v in observations.values())
  enabled=c['mode']=='candidate_enabled'
  if not enabled:
   request(1,expect=False);spin_for(.15);assert not observations[1]
  else:
   for extra in[dict(duration=.049),dict(duration=2.101),dict(addresses=[81]),dict(write=True),dict(valid_for=.1),dict(mode=1),dict(operation=3)]:request(1,expect=False,**extra)
   start=time.monotonic();msg=request(1,duration=.2);request(3,duration=.2);spin_until(lambda:all(len(valid(a))>=3 for a in(1,3)))
   request(1,duration=.2,expect=False);request(1,operation=2,duration=0.,client='other177',expect=False)
   # Same request ID+payload may replay its cached ACK, but must not renew the interval.
   before=len(responses);pubs[1].publish(msg);spin_until(lambda:len(responses)>before);spin_until(lambda:time.monotonic()>start+.25);checkpoint('first_intervals_expired');counts=[len(valid(a))for a in(1,3)];assert min(counts)>=10
   spin_for(.08);assert counts==[len(valid(a))for a in(1,3)]
   request(1,duration=.4);spin_until(lambda:len(valid(1))>=counts[0]+3);request(1,operation=2,duration=0.);spin_for(.04);n=len(valid(1));spin_for(.08);assert len(valid(1))==n;checkpoint('cancelled')
   request(1,duration=.4);spin_until(lambda:len(valid(1))>=n+3);request(1,kind=2,operation=2,duration=0.);spin_for(.05);n=len(valid(1));spin_for(.08);assert len(valid(1))==n;checkpoint('STOP_cancels_disabled_read')
  # The same ordinary active producer/STOP sequence runs on baseline/default/opt-in nodes.
  for a in(1,3):request(a,kind=2,operation=1,duration=0.,client='active177')
  spin_until(lambda:all(states[a].phase==2 and states[a].status==1 for a in(1,3)))
  if enabled:request(1,duration=.1,expect=False)
  until=time.monotonic()+.35;targetseq=0;due=time.monotonic()
  while time.monotonic()<until:
   now=time.monotonic()
   if now>=due:
    targetseq+=1;due+=.002
    for a in(1,3):
     target=MotorSetpoint(client_id='active177',request_id=targetseq,sequence=targetseq,valid_for=.05,target=MotorTarget(mode=1,kd=1.));target.header.stamp=node.get_clock().now().to_msg();targets[a].publish(target)
   rclpy.spin_once(node,timeout_sec=.0005)
  assert all(any(v.valid and v.source_id=='active177'for v in native[a])for a in(1,3));checkpoint('active_observation_unchanged')
  for a in(1,3):request(a,kind=2,operation=2,duration=0.)
  spin_until(lambda:all(states[a].phase==states[a].status==0 and not states[a].target_active and not states[a].active_source for a in(1,3)));off=time.monotonic();spin_for(.04);checkpoint('ordinary_STOP_off')
  if enabled:
   counts=[len(valid(a))for a in(1,3)];request(1,duration=2.1);request(3,duration=2.1);spin_for(2.15);checkpoint('postSTOP_full_finite_read');assert all(len(valid(a))>=counts[i]+150 for i,a in enumerate((1,3)))
   finalcounts=[len(valid(a))for a in(1,3)];spin_for(.08);assert finalcounts==[len(valid(a))for a in(1,3)]
  else:spin_for(2.1);assert all(not v for v in observations.values())
  assert all(s.phase==s.status==0 and not s.target_active and not s.active_source for s in states.values());checkpoint('finished_disabled')
 except BaseException as e:fault=repr(e)
 finally:
  # Scope is proven private before any launch; only these owned process groups are signalled.
  cleanup=[]
  for name in ['A','B','C','simulator','broker']:
   p=children.get(name)
   if not p:continue
   if p.poll()is None:
    os.killpg(p.pid,signal.SIGINT)
    try:p.wait(timeout=3.)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=2.)
   cleanup.append(dict(name=name,pid=p.pid,returncode=p.returncode,reaped=p.poll()is not None))
  for f in logs:f.close()
  node.destroy_node();rclpy.shutdown()
  with(out/'records.jsonl').open('x')as f:
   for row in records:f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
  result=dict(completed=fault is None,error=fault,source=ref(__file__),configuration=c,requests=requests,checkpoints=checkpoints,children=cleanup,records=ref(out/'records.jsonl'),hardware_admission=False,scope='Private simulated protocol only; independent raw timing/STOP/default comparison audit still required.')
  write(out/'RESULT.json',result)
 print(json.dumps(dict(completed=fault is None,error=fault,records=len(records),children=cleanup)),flush=True)
 return int(fault is not None)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True);a=p.parse_args();out=Path(a.output);out.mkdir();raise SystemExit(run(json.loads(Path(a.config).read_text()),out))
