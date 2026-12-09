"""Finite ROS source integration checks with synthetic feedback; no motor driver.

Tests source routing/guards/withdrawal. They do not prove broker STOP, actual
motor dynamics, or current-hardware admission.
"""
from pathlib import Path
import csv,json,os,select,subprocess,sys,time
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from dm_motor_interfaces.msg import MotorState,MotorSetpoint,MotorRequest
from can_bus.msg import Frame,Status

case,out,binary=sys.argv[1:];out=Path(out);out.mkdir();prefix=f'/dwell_relative_private418_689_{os.getpid()}_{time.monotonic_ns()}'
assert os.environ['ROS_DOMAIN_ID']=='209'
client='b_private_source';epoch=689;token='B689';anchor=-5.0391;absolute=-330.0442
plan=[]
for t,code in [(0.,None),(.002,2049)]+[((150+i)/500.,2049-(59*i+50)//100)for i in range(101)]+[(6.,None)]:
 plan.append(dict(time=t,axis=2,position=0.,velocity=0.,kp=0.,kd=819.5*5/4095,torque=0. if code is None else(code+.5)*20/4095-10))
with(out/'plan.csv').open('x')as f:
 w=csv.DictWriter(f,fieldnames=list(plan[0]));w.writeheader();w.writerows(plan)
rclpy.init();node=rclpy.create_node('b_private_source_check',enable_rosout=False,start_parameter_services=False);qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
sp={a:node.create_publisher(MotorState,prefix+f'/motor_{a}/state',qos)for a in(1,2,3)};bp=node.create_publisher(Status,prefix+'/can/status',qos);fp=node.create_publisher(Frame,prefix+f'/can/clients/{token}/rx',qos)
targets=[];withdraw=[];subs=[]
subs.append(node.create_subscription(MotorSetpoint,prefix+'/motor_2/target',lambda m:targets.append(dict(at=time.monotonic(),sequence=m.sequence,source=m.client_id,kp=m.target.kp,velocity=m.target.velocity,kd=m.target.kd,torque=m.target.torque)),10))
for i in range(3):subs.append(node.create_subscription(MotorSetpoint,prefix+'/motor_2/target',lambda m:None,10))
subs.append(node.create_subscription(MotorRequest,prefix+'/motor_2/control',lambda m:withdraw.append(dict(at=time.monotonic(),source=m.client_id,request_id=m.request_id,kind=m.kind,operation=m.operation)),10))
commands=[str(binary),'--plan',str(out/'plan.csv'),'--client',client,'--commands',str(out/'commands.jsonl'),'--summary',str(out/'source.json'),'--guard-token',token,'--guard-epoch',str(epoch),'--entry-native',str(anchor),'--entry-absolute',str(absolute),'--topic-prefix',prefix]
started=time.monotonic();process=subprocess.Popen(commands,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=(out/'stderr.log').open('x'),text=True,bufsize=1);os.set_blocking(process.stdout.fileno(),False)
phase='discover';active=False;go=None;ready=None;arm=None;sent_go=None;sent_abort=False;events=[];buffer='';lastpub=0.;problem=None

def code(v,lo,hi,n):return max(0,min(n,int((v-lo)*n/(hi-lo))))
def publish(now):
 elapsed=0. if go is None else now-go
 fault=go is not None and elapsed>.05
 for a in(1,2,3):
  s=MotorState();s.motor_id=a;s.master_id=0;s.simulated=True;s.mode=1;s.direction=1.;s.pmax=12.5;s.vmax=50.;s.tmax=10.;s.ready=True;s.absolute_position_valid=True;s.feedback_fresh=True;s.mos_temperature=25;s.rotor_temperature=25
  s.position=absolute if a==2 else 7.;s.native_position=anchor if a==2 else 7.;s.status=1 if a==2 and active or a==1 and case=='peer_active'and fault else 0;s.phase=2 if s.status else 0
  s.target_active=a==2 and active and bool(targets);s.active_source=client if s.target_active else '';sp[a].publish(s)
 b=Status();b.ready=True;b.endpoint_ready=True;b.epoch=epoch+(1 if case=='wrong_epoch'and fault else 0);b.backend='virtual';b.client_names=[prefix+'/motor_2/motor_controller'];b.client_tokens=[token];b.client_faults=[False];bp.publish(b)
 if case=='stale'and fault:return
 position=anchor-(min(elapsed*.11,.15)if case=='normal'and go is not None else 0.)
 p=code(position,-12.5,12.5,65535);v=code(-.11 if go is not None and case=='normal'else 0.,-50,50,4095);torque=code(-.1 if active else 0.,-10,10,4095)
 f=Frame();f.can_id=0;f.length=8;f.received_steady=time.monotonic_ns();f.data=[(0x12 if active else 2),p>>8,p&255,v>>4,((v&15)<<4)|(torque>>8),torque&255,25,25];fp.publish(f)
try:
 while time.monotonic()-started<12:
  now=time.monotonic()
  if now-lastpub>=.002:publish(now);lastpub=now
  for _ in range(8):rclpy.spin_once(node,timeout_sec=0.)
  try:data=os.read(process.stdout.fileno(),65536).decode()
  except BlockingIOError:data=""
  if data:
   buffer+=data
   while '\n'in buffer:
    line,buffer=buffer.split('\n',1)
    if not line:continue
    e=json.loads(line);events.append(e)
    if e['type']=='READY':ready=now;active=True;phase='enable'
    elif e['type']=='ARMED':arm=now;phase='armed'
    elif e['type']=='START':go=e['started'];phase='running'
  if phase=='enable'and now-ready>=.03:process.stdin.write('ARM\n');process.stdin.flush();phase='arming'
  if phase=='armed'and now-arm>=.03 and len(targets)>=3:process.stdin.write('GO\n');process.stdin.flush();sent_go=now;phase='starting'
  if case=='eof'and go is not None and now-go>.05 and not sent_abort:process.stdin.close();sent_abort=True
  if process.poll()is not None:break
  time.sleep(.0002)
 else:raise RuntimeError('source integration deadline expired')
 rc=process.wait(timeout=2)
 for _ in range(10):rclpy.spin_once(node,timeout_sec=.002)
 result=json.loads((out/'source.json').read_text());assert withdraw and all(v['source']==client and v['kind']==MotorRequest.OPERATION and v['operation']==MotorRequest.NEUTRAL for v in withdraw)
 assert targets and all(v['source']==client and v['kp']==0 and v['velocity']==0 for v in targets)
 seq=[v['sequence']for v in targets];assert seq==list(range(seq[0],seq[-1]+1))
 expected={'normal':'positioning_trip','stale':'B sample freshness','peer_active':'A/C must remain disabled','wrong_epoch':'B private bus','eof':'stdin_eof','stalled':'finite_duration'}[case]
 assert expected in result['reason'],(case,result['reason'])
 assert result['success']==(case=='normal')and rc==(0 if case=='normal'else 1),(case,rc,result)
 if case=='normal':assert .5<result['ended']-result['started']<2.
 report=dict(passed=True,case=case,returncode=rc,reason=result['reason'],targets=len(targets),withdrawals=len(withdraw),events=events,scope='Synthetic ROS source guard/withdrawal only; no motor driver, independent STOP or mechanical qualification',hardware_calls=0)
except BaseException as e:
 problem=repr(e);report=dict(passed=False,case=case,error=problem,events=events,targets=len(targets),withdrawals=withdraw)
finally:
 if process.poll()is None:process.terminate()
 try:process.wait(timeout=2)
 except subprocess.TimeoutExpired:process.kill();process.wait(timeout=2)
 node.destroy_node();rclpy.shutdown();report.update(started=started,finished=time.monotonic(),source_process_reaped=True);(out/'RESULT.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report))
if problem:raise RuntimeError(problem)
