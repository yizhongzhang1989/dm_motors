#!/usr/bin/env python3
"""Independent experiment monitor; failures neutralize this run, normal end or STOP disables."""
import argparse,json,math,os,signal,sys,time,uuid
from pathlib import Path


class EndPolicy:
 """A failure can never become successful completion or acquire STOP permission."""
 def __init__(self,duration):
  self.duration=duration;self.started=None;self.mode=None;self.reason='';self.failure=False
 def begin(self,started,now):
  if self.mode is not None or self.started is not None or type(started) not in (int,float) or not math.isfinite(started) or not 0<=now-started<=.2:
   raise ValueError('RUNNING requires one fresh actual native START timestamp')
  self.started=started
 def finish(self,now):
  if self.mode is not None or self.started is None or now<self.started+self.duration:
   raise ValueError('FINISH requires the full duration after actual START and no prior failure')
  self.mode='stop';self.reason='Parent FINISH'
 def abort(self,reason):
  if self.mode is None:self.mode='neutral';self.reason=reason;self.failure=True
 def operator_stop(self):
  self.mode='stop';self.reason='Operator STOP';self.failure=True


def controller_withdrawal_needed(mode,phase,confirmed,inhibited,fresh,requested):
 # STOPPING owns its own motor retries. Another STOP after it reaches IDLE
 # starts a new confirmation cycle, so two monitors must not continually renew it.
 if not requested or not fresh:return True
 if mode=='stop':return not (phase==4 or (phase in (0,5) and confirmed))
 return not (inhibited or phase==0)


def validate(c):
 def require(ok,message):
  if not ok:raise ValueError(message)
 require(c['schema']==2 and [a['motor_id'] for a in c['axes']]==[1,2,3], 'Expected schema 2 and motor IDs 1/2/3')
 require([a['namespace'] for a in c['axes']]==['/motor_1','/motor_2','/motor_3'], 'Unexpected motor namespaces')
 require(c['bilateral_namespace']=='/bilateral_control', 'Unexpected bilateral namespace')
 require(isinstance(c.get('session'),str) and bool(c['session']), 'Bound bilateral operator session required')
 for a in c['axes']:
  require(type(a['origin']) in (int,float) and math.isfinite(a['origin']), 'Finite origins required')
  require(isinstance(a.get('sources'),list) and all(isinstance(s,str) and s for s in a['sources']), 'Bound source IDs required')
 require('guards' not in c, 'Removed motion/temperature guards; record legacy options as ignored metadata')
 require(c.get('protocol','sweep') in ('sweep','release','long_variable','long_variable_pilot'), 'Unknown guard protocol')
 for key in ('motion_duration_s','max_total_duration_s'):
  require(type(c.get(key)) in (int,float) and math.isfinite(c[key]) and c[key]>0, key+' must be positive and finite')
 require(c['max_total_duration_s']>c['motion_duration_s'], 'Total deadline must exceed the planned motion duration')
 result=Path(c['result_path'])
 require(result.is_absolute() and result.parent.is_dir() and not result.exists(), 'New absolute result path with existing parent required')


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',type=Path,required=True);p.add_argument('--execute',action='store_true');args=p.parse_args()
 c=json.loads(args.config.read_text());validate(c)
 if not args.execute:print(json.dumps(dict(type='PLAN',config=c)));return
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import qos_profile_sensor_data
 from rclpy.signals import SignalHandlerOptions
 from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorRequest,BilateralState
 from dm_motor_interfaces.srv import BilateralControl
 from collections import deque
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
 n=Node('independent_three_axis_monitor_'+uuid.uuid4().hex[:8],start_parameter_services=False)
 s={};f={};received={};positions={a:deque(maxlen=1500) for a in [1,2,3]};b=[None];sub=[];pub={}
 def state(a,m):s[a]=m;received['s'+str(a)]=time.monotonic()
 def feedback(a,m):f[a]=m;received['f'+str(a)]=time.monotonic();positions[a].append((m.receive_time,m.position))
 def follow(m):b[0]=m;received['b']=time.monotonic()
 for a in c['axes']:
  i=a['motor_id'];ns=a['namespace'];pub[i]=n.create_publisher(MotorRequest,ns+'/control',64)
  sub.append(n.create_subscription(MotorState,ns+'/state',lambda m,i=i:state(i,m),qos_profile_sensor_data))
  sub.append(n.create_subscription(MotorFeedback,ns+'/feedback',lambda m,i=i:feedback(i,m),qos_profile_sensor_data))
 sub.append(n.create_subscription(BilateralState,c['bilateral_namespace']+'/state',follow,qos_profile_sensor_data))
 control=n.create_client(BilateralControl,c['bilateral_namespace']+'/operator_control')
 client='rig_monitor_'+uuid.uuid4().hex;counter=0;started=time.monotonic();armed=False;ready=False;seq=-1;ping=started;buf=b'';fence=None;stop_counts={};stop_positions={};last_send=0.;last_service=0.;pending=None;service_fence=0.;proof=False;neutral_proof=False;stationary=False;output_errors={};signal_received=[None];watch_controller=False
 policy=EndPolicy(c['motion_duration_s'])
 for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:signal_received.__setitem__(0,'Monitor interrupted'))
 os.set_blocking(sys.stdin.fileno(),False)
 def emit(**kw):
  try:print(json.dumps(kw,allow_nan=False),flush=True)
  except (BrokenPipeError,OSError):pass
 def fresh(now):
  return len(s)==3 and len(f)==3 and b[0] is not None and 0<=now-received['b']<.2 and all(s[i].motor_id==i and s[i].ready and not s[i].simulated and not s[i].host_fault and not s[i].device_fault and all(math.isfinite(v) for v in (f[i].receive_time,f[i].position,f[i].velocity,f[i].torque,s[i].feedback_receive_time)) and 0<=now-f[i].receive_time<.08 and 0<=now-s[i].feedback_receive_time<.08 and now-received['s'+str(i)]<.08 and now-received['f'+str(i)]<.08 for i in [1,2,3])
 def withdraw(now):
  nonlocal counter,last_send,last_service,pending
  if now-last_send<.05:return
  operation=MotorRequest.DISABLE if policy.mode=='stop' else MotorRequest.NEUTRAL
  for axis in c['axes']:
   i=axis['motor_id']
   for source in ([client] if policy.mode=='stop' else axis['sources']):
    counter+=1;m=MotorRequest(client_id=source,request_id=(1<<62)+100+counter,valid_for=.3,kind=MotorRequest.OPERATION,operation=operation);m.header.stamp=n.get_clock().now().to_msg()
    try:pub[i].publish(m)
    except Exception as error:output_errors[str(i)]=str(error)
  controller_needed=controller_withdrawal_needed(policy.mode,b[0].phase if b[0] else None,
   b[0].stop_confirmed if b[0] else False,b[0].output_inhibited if b[0] else False,
   b[0] is not None and 0<=now-received['b']<.2,last_service>0)
  if controller_needed and (policy.mode=='stop' or watch_controller) and now-last_service>=.2 and control.service_is_ready() and (pending is None or pending.done()):
   req=BilateralControl.Request(operation=BilateralControl.Request.STOP if policy.mode=='stop' else BilateralControl.Request.NEUTRAL,session=c['session'],valid_for=.3);req.header.stamp=n.get_clock().now().to_msg()
   try:pending=control.call_async(req)
   except Exception as error:output_errors['bilateral']=str(error)
   last_service=now
  last_send=now
 try:
  while True:
   try:
    rclpy.spin_once(n,timeout_sec=.001);now=time.monotonic()
    if signal_received[0]:policy.abort(signal_received[0])
    if not rclpy.ok():policy.abort('ROS shutdown')
    if policy.mode is None:
     try:
      while True:
       chunk=os.read(sys.stdin.fileno(),65536)
       if not chunk:policy.abort('Parent pipe EOF');break
       buf+=chunk
       if len(buf)>65536:raise ValueError('Parent protocol overflow')
     except BlockingIOError:pass
     while b'\n' in buf and policy.mode is None:
      line,buf=buf.split(b'\n',1);msg=json.loads(line);kind=msg['type']
      if type(msg.get('seq')) is not int or msg['seq']<=seq:raise ValueError('Nonmonotonic parent sequence')
      seq=msg['seq'];stamp=msg.get('sent_time')
      if type(stamp) not in [float,int] or not math.isfinite(stamp) or not -.02<=now-stamp<=.2:raise ValueError('Expired parent request')
      if kind=='STOP':policy.operator_stop()
      elif kind=='ABORT':policy.abort('Parent ABORT')
      elif kind=='FINISH':policy.finish(now)
      elif kind=='ARM':
       if not ready or armed:raise ValueError('ARM requires stopped READY state')
       armed=True;ping=stamp;emit(type='ARMED',time=now)
      elif kind=='BILATERAL':
       if not armed:raise ValueError('BILATERAL before ARM')
       watch_controller=True;ping=stamp
      elif kind=='RUNNING':
       if not armed:raise ValueError('RUNNING before ARM')
       policy.begin(msg.get('started'),now);ping=stamp
      elif kind=='PING':
       if not armed:raise ValueError('PING before ARM')
       ping=stamp
      else:raise ValueError('Unknown parent command')
     if now-started>c['max_total_duration_s']:policy.abort('Total deadline expired without successful FINISH')
     if not ready and fresh(now) and all(s[i].phase==0 and s[i].status==0 and not s[i].target_active and not s[i].active_source for i in [1,2,3]) and b[0].phase==0 and b[0].stop_confirmed:
      ready=True;emit(type='READY',time=now)
     if armed:
      if now-ping>.2:policy.abort('Parent heartbeat timeout')
      elif not fresh(now):policy.abort('State/feedback freshness or fault')
   except Exception as error:policy.abort('Monitor exception: '+repr(error))
   now=time.monotonic()
   if policy.mode is not None:
    if fence is None:
     fence=now;stop_counts={i:f[i].feedback_count for i in f};stop_positions={i:f[i].position for i in f};emit(type='STOPPING' if policy.mode=='stop' else 'NEUTRALIZING',reason=policy.reason,failure=policy.failure,time=fence)
    if pending is not None and pending.done():
     reply=pending.result()
     if not reply.success:output_errors['bilateral']=reply.message
     pending=None;service_fence=now
    new_feedback=pending is None and len(s)==3 and len(f)==3 and b[0] is not None and received['b']>max(fence,service_fence) and now-received['b']<.2 and all(fence<f[i].receive_time<=now and fence<s[i].feedback_receive_time<=now and now-f[i].receive_time<.08 and now-s[i].feedback_receive_time<.08 and f[i].feedback_count>stop_counts.get(i,-1) for i in [1,2,3])
    proof=new_feedback and b[0].stop_confirmed and b[0].phase in (0,5) and all(s[i].status==0 and s[i].phase in (0,4) and not s[i].target_active and not s[i].task_active and not s[i].active_source for i in [1,2,3])
    neutral_proof=new_feedback and (b[0].output_inhibited or b[0].phase==BilateralState.IDLE) and all(not s[i].target_active and not s[i].task_active and (s[i].output_inhibited or s[i].status==0) for i in [1,2,3])
    windows={i:[q for t,q in positions[i] if now-.2<=t<=now] for i in [1,2,3]};stationary=all(len(v)>30 and max(v)-min(v)<.003 for v in windows.values())
    if policy.mode=='neutral' and (neutral_proof or now-fence>=2.):break
    if policy.mode=='stop' and ((proof and stationary and now-fence>=.25) or now-fence>=5.):break
    # A new STOP re-enters the controller's stop-confirmation lifecycle. Do not
    # invalidate a fresh proof while waiting for the stationary observation.
    if not (proof if policy.mode=='stop' else neutral_proof):withdraw(now)
 finally:
  if policy.mode is None:policy.abort('Monitor exit before completion')
  try:
   if not (proof if policy.mode=='stop' else neutral_proof):withdraw(time.monotonic()+.05)
  except Exception as error:output_errors['final']=str(error)
 result=dict(type='RESULT',success=policy.mode=='stop' and proof and stationary and not policy.failure,stop_confirmed=proof if policy.mode=='stop' else False,neutral_confirmed=neutral_proof,stationary_observed=stationary,failure=policy.failure,reason=policy.reason,withdrawal=policy.mode,started=started,motion_started=policy.started,motion_duration_s=policy.duration,stop_requested=fence if policy.mode=='stop' else None,neutral_requested=fence if policy.mode=='neutral' else None,finished=time.monotonic(),output_errors=output_errors,counts={i:f[i].feedback_count for i in f},post_stop_max_displacement={i:max([abs(q-stop_positions.get(i,q)) for t,q in positions[i] if fence is not None and t>=fence] or [0.]) for i in [1,2,3]})
 with Path(c['result_path']).open('x') as out:out.write(json.dumps(result,indent=2)+'\n')
 emit(**result);n.destroy_node();rclpy.shutdown()
 if not result['success']:raise SystemExit(1)

if __name__=='__main__':main()
