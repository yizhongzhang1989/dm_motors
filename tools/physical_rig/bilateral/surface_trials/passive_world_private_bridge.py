"""Private209 CAN adapter for frozen311 passive coupled physics and delayed replies."""
from pathlib import Path
import sys,os,time,json,hashlib,signal,fcntl,gc,heapq,traceback
path,digest=sys.argv[1:];payload=Path(path).read_bytes();assert hashlib.sha256(payload).hexdigest()==digest;c=json.loads(payload)
assert c['virtual']is True and c['domain']==209 and c['prefix']=='/session312/c_balanced'and os.environ.get('ROS_DOMAIN_ID')=='209'
spec=c['world'];assert spec['passive_substeps']==1 and spec['command_extra_ns']==5000000
for r in(spec['binary'],spec['wrapper'],spec['model']):assert hashlib.sha256(Path(r['path']).read_bytes()).hexdigest()==r['sha256']
sys.path.insert(0,str(Path(spec['wrapper']['path']).parent))
from onset_shared_world import World
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from can_bus.msg import Frame,Status
from dm_motor_interfaces.msg import SimulationState

def write(p,v):
 p=Path(p);temporary=p.with_suffix(p.suffix+'.tmp')
 with temporary.open('x')as f:json.dump(v,f,allow_nan=False)
 assert not p.exists();temporary.rename(p)

O=Path(c['output'])/'world';assert O.is_dir();lock=open('/dev/shm/dm-onset-world-209.lock','a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=rclpy.create_node('private_passive_world',enable_rosout=False,start_parameter_services=False)
os.sched_setaffinity(0,{10});started=time.monotonic_ns();world=World(spec['binary']['path'],spec['binary']['sha256'],spec['model']['path'],c['origins'],start_ns=started,gap=spec['gap'],phase=spec['phase'],passive_substeps=1)
running=True;problem=None;problem_trace=None;bus=None;epoch=None;commands=[];advances=[];states=[];reply_rows=[];pending=[];advance_costs=[];serial=0;ready=False;physical_failure=None;last_state=started;last_advance=started;enabled_seen=False;last_disabled_since=None;last_yield=started
qos=QoSProfile(depth=16384,reliability=ReliabilityPolicy.RELIABLE);pub=node.create_publisher(Frame,c['prefix']+'/can/main/wire_rx',qos)
physical={i:node.create_publisher(SimulationState,c['prefix']+'/device_'+str(i)+'/simulation/state',QoSProfile(depth=16,reliability=ReliabilityPolicy.BEST_EFFORT))for i in(1,2,3)}
fields=['simulation_time','position','encoder_position','velocity','motor_torque','external_torque','gravity_torque','friction_torque','contact_torque','net_torque','load_torque','mechanical_energy','rotor_temperature','mos_temperature','bus_voltage','external_remaining','bristle_displacement','bristle_energy','total_storage']
def stop(*_):
 global running
 running=False
signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
def got_status(v):
 global bus,epoch
 assert v.backend=='virtual'and not v.port and not v.error
 if epoch is not None:assert v.epoch==epoch
 epoch=v.epoch;bus=(time.monotonic_ns(),v)
def receive(v):
 if v.can_id>2047 or v.length!=8 or len(v.data)!=8 or any((v.extended,v.rtr,v.error,v.fd,v.brs,v.channel)):return
 assert bus is not None and bus[1].ready and time.monotonic_ns()-bus[0]<500000000
 at=time.monotonic_ns();scheduled=at+spec['command_extra_ns'];world.receive(v.can_id,v.data,scheduled)
 commands.append(dict(at=at,scheduled=scheduled,wire_ns=v.received_steady,id=v.can_id,data=list(v.data)))
subs=[node.create_subscription(Status,c['prefix']+'/can/main/status',got_status,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)),node.create_subscription(Frame,c['prefix']+'/can/main/wire_tx',receive,qos)]
gc.collect();gc.disable()
try:
 while running:
  batch_start=time.monotonic_ns()
  for _ in range(32):
   rclpy.spin_once(node,timeout_sec=0.)
   if time.monotonic_ns()-batch_start>=250000:break
  now=time.monotonic_ns();assert now-started<40000000000,'finite private world deadline'
  if now-last_advance>=500000:
   cost_start=time.monotonic_ns();world.advance(now);advance_costs.append(dict(at=now,elapsed=time.monotonic_ns()-cost_start,model_delta=now-last_advance));advances.append(now);last_advance=now
   for identity,data in world.replies():
    is81=identity==0 and data[0]==3 and data[1]==0 and data[2]in(51,85)and data[3]==81
    extra=spec['native81_extra_ns']if is81 else spec['compact_extra_ns']
    serial+=1;heapq.heappush(pending,(now+extra,serial,now,identity,data,is81))
   current_enabled=world.state(3)[1][0]==1
   if current_enabled:enabled_seen=True;last_disabled_since=None
   elif enabled_seen and last_disabled_since is None:last_disabled_since=now
   peaks=world.peaks();bad=next((k for k,lim in(('speed',.5),('torque',.8),('travel',.20),('C_enabled_travel',.020))if max(peaks[i][k]for i in(1,3))>lim),None)
   if bad and physical_failure is None:
    physical_failure=dict(at=now,bound=bad,peaks=peaks);write(O/'PHYSICAL-FAILURE.json',physical_failure)
  while pending and pending[0][0]<=now:
   due,number,available,identity,data,is81=heapq.heappop(pending);at=time.monotonic_ns();msg=Frame(can_id=identity,length=8,data=data,received_steady=at);msg.header.stamp=node.get_clock().now().to_msg();pub.publish(msg)
   reply_rows.append(dict(serial=number,available=available,due=due,published=at,id=identity,data=data,native81=is81))
  if bus is not None and bus[1].ready:
   assert now-bus[0]<500000000
   if now-last_state>=2000000:
    row=dict(at=now,axes={})
    for axis in(1,2,3):
     values,flags=world.state(axis);row['axes'][str(axis)]=dict(values=values,flags=flags)
     kw=dict(zip(fields,values));kw['simulation_time']=started*1e-9+values[0]
     msg=SimulationState(motor_id=axis,can_bus_namespace=c['prefix']+'/can/main',virtual_bus_confirmed=True,enabled=bool(flags[0]),status=flags[0],integration_steps=flags[2],accepted_commands=flags[1],external_source='frozen311-passive-coupling'if axis!=2 else'',**kw);msg.header.stamp=node.get_clock().now().to_msg();physical[axis].publish(msg)
    states.append(row);last_state=now
    if not ready and len(reply_rows)>=20:
     assert all(world.state(i)[1][0]==0 for i in(1,2,3));write(O/'READY.json',dict(at=now,pid=os.getpid(),epoch=epoch,passive_substeps=1,config_sha256=digest));ready=True
  if time.monotonic_ns()-last_yield>=500000:
   time.sleep(.00005);last_yield=time.monotonic_ns()
except BaseException as ex:
 problem=repr(ex);problem_trace=traceback.format_exc();write(O/'FAILED.json',dict(at=time.monotonic_ns(),problem=problem,traceback=problem_trace))
finally:
 final={str(i):world.state(i)for i in(1,2,3)};peaks=world.peaks();stats=world.coupling_stats();world.close();gc.enable();node.destroy_node();rclpy.shutdown();lock.close()
 write(O/'RECORDS.json',dict(origin_ns=started,commands=commands,advances=advances,states=states,replies=reply_rows,advance_costs=advance_costs,pending_reply_count=len(pending)))
 write(O/'RESULT.json',dict(passed=problem is None and physical_failure is None and all(v[1][0]==0 for v in final.values()),problem=problem,problem_trace=problem_trace,physical_failure=physical_failure,final_states=final,peaks=peaks,integration=stats,last_disabled_seen_ns=last_disabled_since,final_model_ns=last_advance,source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),config_sha256=digest,hardware_admission=False))
if problem or physical_failure:raise RuntimeError(problem or str(physical_failure))
print(dict(commands=len(commands),replies=len(reply_rows),physical_failure=physical_failure),flush=True)
