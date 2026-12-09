#!/usr/bin/env python3
"""Finite three-motor trial: normal end/operator STOP disables; failures withdraw this run."""
import argparse,hashlib,json,math,signal,sys,time,uuid,os,subprocess,struct,shutil
from collections import deque
from pathlib import Path
from long_protocol import Protocol as LongProtocol, BUFFER_BYTES as LONG_BUFFER_BYTES
from start_preparation import prepare_start
from position_stationarity import position_stationarity
from startup_guard import (check_stage, discovery_deadline, native_deadline, native_ready, check_deadline,
 observations_after_fence, wait_fresh_observations)
from capability_handshake import read_capabilities, DEADLINE_ERROR as CAPABILITY_DEADLINE_ERROR
from stop_guard import controller_withdrawal_needed
HERE = Path(__file__).resolve().parent
W = HERE.parents[2]
if not (W / 'src/dm_motor_control').is_dir():
 raise RuntimeError('Run this tool from its repository checkout')
FIELDS=('control_mode','coupling_mode','direction','stiffness','coupling_damping','local_damping','rate','required_velocity_bandwidth','operator_timeout','target_validity','max_torque','friction_compensation_enabled','friction_compensation_fraction','friction_torque_limit','extra_viscous_a','extra_viscous_b','extra_viscous_velocity_limit','system_parameters_file','config_file','spring_high_frequency_ratio','spring_transition_time','common_velocity_high_frequency_ratio','common_velocity_transition_time')

def verify_spring_response(configuration,ratio,transition_time):
 if not math.isfinite(ratio) or not 0<ratio<=1 or not math.isfinite(transition_time) or not 0<transition_time<=.5:
  raise ValueError('Spring response requires ratio in (0,1] and transition time in (0,0.5] seconds')
 actual_ratio=configuration.get('spring_high_frequency_ratio');actual_time=configuration.get('spring_transition_time')
 # Legacy controllers have neither parameter and no spring shaping. A shaped
 # acquisition requires explicit readback of both fixed startup parameters.
 if actual_ratio is None and actual_time is None and ratio==1:return
 if actual_ratio!=ratio or actual_time!=transition_time:raise RuntimeError('Controller spring response differs from explicitly requested acquisition settings')

def verify_common_velocity_response(configuration,ratio=None,transition_time=None):
 # Omitted expectations require the legacy/unshaped path. An enabled controller
 # shelf must be requested explicitly; this tool only reads its fixed parameters.
 if (ratio is None)!=(transition_time is None):
  raise ValueError('Common velocity response requires both explicit ratio and transition time, or neither')
 def valid(r,t):
  return type(r) in (int,float) and math.isfinite(r) and 0<r<=1 and type(t) in (int,float) and math.isfinite(t) and t>0
 if ratio is not None and not valid(ratio,transition_time):
  raise ValueError('Common velocity response requires ratio in (0,1] and positive finite transition time')
 actual_ratio=configuration.get('common_velocity_high_frequency_ratio')
 actual_time=configuration.get('common_velocity_transition_time')
 if actual_ratio is None and actual_time is None:
  if ratio is not None and ratio<1:
   raise RuntimeError('Controller lacks the explicitly requested common velocity response parameters')
  return dict(parameters_available=False,enabled=False,legacy_unshaped=True,
   high_frequency_ratio=None,transition_time=None)
 if not valid(actual_ratio,actual_time):
  raise RuntimeError('Controller common velocity response readback is incomplete or invalid')
 if ratio is None:
  if actual_ratio!=1:raise RuntimeError('Enabled common velocity response requires explicit acquisition settings')
 elif actual_ratio!=ratio or actual_time!=transition_time:
  raise RuntimeError('Controller common velocity response differs from explicitly requested acquisition settings')
 return dict(parameters_available=True,enabled=actual_ratio<1,legacy_unshaped=False,
  high_frequency_ratio=actual_ratio,transition_time=actual_time)

def condition_settings(condition,extra_viscous_a=None,friction_fraction=None):
 if extra_viscous_a is not None and (type(extra_viscous_a) not in (int,float) or not math.isfinite(extra_viscous_a) or extra_viscous_a<0):
  raise ValueError('extra-viscous-a must be finite and nonnegative')
 if friction_fraction is not None:
  if type(friction_fraction) not in (int,float) or not math.isfinite(friction_fraction) or not 0<=friction_fraction<=1:
   raise ValueError('friction-fraction must be finite and in [0,1]')
  if condition not in ('bilateral_friction','unilateral_friction'):raise ValueError('friction-fraction requires a friction-enabled condition')
 if condition=='passive':
  if extra_viscous_a is not None:raise ValueError('extra-viscous-a requires a non-passive condition')
  return {}
 if condition not in ('bilateral_no_friction','bilateral_friction','unilateral_friction'):
  raise ValueError('Unknown coupling trial condition')
 result=dict(coupling_mode='a_leads_b' if condition=='unilateral_friction' else 'bilateral',
  friction_compensation_enabled=condition!='bilateral_no_friction')
 if extra_viscous_a is not None:result['extra_viscous_a']=float(extra_viscous_a)
 if friction_fraction is not None:result['friction_compensation_fraction']=float(friction_fraction)
 return result

def controller_stopped(phase, confirmed):
 # BilateralState.IDLE=0, FAULT=5. A completed fault stop is still a stop;
 # it must not turn a failed trajectory into a pass or permit automatic START.
 return phase in (0,5) and confirmed is True

def stopped_after_fence(states,feedback,bilateral,controller_arrival,fence,now):
 return (bilateral is not None and controller_arrival>fence and
  controller_stopped(bilateral.phase,bilateral.stop_confirmed) and
  all(a in states and a in feedback and states[a].phase==0 and states[a].status==0 and
   not states[a].active_source and not states[a].target_active and not states[a].task_active and
   fence<states[a].feedback_receive_time<=now and fence<feedback[a].receive_time<=now and
   now-states[a].feedback_receive_time<.02 and now-feedback[a].receive_time<.02 for a in (1,2,3)))

def geometry(speed,protocol='sweep',release_plateau=.6):
 if not math.isfinite(release_plateau) or not .6<=release_plateau<=5.:raise ValueError('release-plateau must be finite and in [0.6,5] seconds')
 if protocol!='release' and release_plateau!=.6:raise ValueError('release-plateau requires release protocol')
 if protocol in ('long_variable','long_variable_pilot'):
  if speed!=13.2:raise ValueError('long_variable requires --speed 13.2; its six levels are fixed')
  plan=LongProtocol(pilot=protocol=='long_variable_pilot')
  return dict(protocol_version=1,duration=plan.duration,distance=plan.max_distance,
   motion_start=plan.motion_start,motion_end=plan.motion_end,motion_duration=plan.motion_duration,
   groups=plan.groups,speeds=[.6,1.5,3.,6.,9.,13.2],step=.6,windows=plan.windows())
 if protocol=='sliding_modal_probe':
  if not math.isfinite(speed) or not 0<speed<=.6:raise ValueError('sliding_modal_probe speed must be in (0,0.6] rad/s')
  return dict(protocol_version=1,ramp=.25,plateau=7.5,distance=speed*7.625,release_time=8.05,observation=5.,neutral_tail=.05,duration=13.1,pulse_duration=.01,last_pulse_end=2.51,sliding_observation=5.54,windows=[])
 if protocol=='release':
  r=max(.25,speed/15.);p=release_plateau;release=.3+r+p
  return dict(protocol_version=2 if p==.6 else 3,ramp=r,plateau=p,distance=speed*(r/2+p),release_time=release,
   observation=5.,neutral_tail=.05,duration=release+5.05,
   windows=[[release-.15,release-.03]])
 if protocol=='modal_probe':return dict(protocol_version=1,duration=7.45,distance=0.,windows=[],pulse_duration=.01,last_pulse_end=2.01,neutral_observation=5.44)
 if protocol=='torque_probe':return dict(protocol_version=1,duration=7.45,distance=0.,windows=[],last_pulse_end=2.4,neutral_observation=5.05)
 if protocol=='stiffness_probe':
  if speed>.3:raise ValueError('stiffness_probe speed must be <=0.3 rad/s')
  return dict(protocol_version=1,ramp=.1,plateau=.1,leg=.3,distance=speed*.2,duration=1.,windows=[])
 if protocol!='sweep':raise ValueError('Unknown protocol')
 r=max(.25,speed/15.);p=.6;leg=2*r+p;distance=speed*(r+p)
 return dict(ramp=r,plateau=p,leg=leg,distance=distance,duration=2*leg+1.05,
  windows=[[.3+r+.15,.3+r+p-.15],[.55+leg+r+.15,.55+leg+r+p-.15]])

def sweep(t,speed,r,p):
 if t<r:
  v=speed*(1-math.cos(math.pi*t/r))/2;d=speed*(t-r*math.sin(math.pi*t/r)/math.pi)/2
 elif t<r+p:v=speed;d=speed*r/2+speed*(t-r)
 else:
  u=min(r,t-r-p);v=speed*(1+math.cos(math.pi*u/r))/2
  d=speed*r/2+speed*p+speed*(u+r*math.sin(math.pi*u/r)/math.pi)/2
 return d,v

def reference(t,start,speed,protocol='sweep',release_plateau=.6):
 if protocol in ('long_variable','long_variable_pilot'):
  r=LongProtocol(pilot=protocol=='long_variable_pilot').reference(t,start);return r.q,r.v,r.phase
 g=geometry(speed,protocol,release_plateau)
 if protocol in ('torque_probe','modal_probe'):return 0.,0.,protocol
 if protocol=='stiffness_probe':
  if t<.1:return start,0.,'baseline'
  if t<.4:
   q,v=sweep(t-.1,speed,.1,.1);return start+q,v,'positive'
  if t<.5:return start+speed*.2,0.,'turnaround'
  if t<.8:
   q,v=sweep(t-.5,speed,.1,.1);return start+speed*.2-q,-v,'negative'
  return start,0.,'settle'
 if protocol in ('release','sliding_modal_probe'):
  if t<.3:return start,0.,'baseline'
  if t<.3+g['ramp']:
   q,v=sweep(t-.3,speed,g['ramp'],g['plateau']);return start+q,v,'ramp'
  if t<g['release_time']:
   return start+speed*g['ramp']/2+speed*(t-.3-g['ramp']),speed,'release_steady'
  return 0.,0.,'release_neutral'  # Simultaneously kp=kd=t=0; q is an encodable unused field.
 if t<.3:return start,0.,'baseline'
 if t<.3+g['leg']:
  q,v=sweep(t-.3,speed,g['ramp'],g['plateau']);return start+q,v,'positive'
 if t<.55+g['leg']:return start+g['distance'],0.,'turnaround'
 if t<.55+2*g['leg']:
  q,v=sweep(t-.55-g['leg'],speed,g['ramp'],g['plateau']);return start+g['distance']-q,-v,'negative'
 return start,0.,'settle'

def directed_reference(t,start,speed,protocol='sweep',direction=1,release_plateau=.6):
 if direction not in (-1,1):raise ValueError('direction must be 1 or -1')
 q,v,phase=reference(t,start,speed,protocol,release_plateau)
 if direction==1:return q,v,phase
 if protocol not in ('release','sliding_modal_probe') or phase!='release_neutral':q=start+direction*(q-start)
 if protocol=='modal_probe':q=0.
 return q,direction*v,phase


def valid_driver_envelope(origin,distance,direction=1):
 if not all(math.isfinite(x) for x in (origin,distance)) or distance<0 or direction not in (-1,1):return False
 end=origin+direction*distance
 return min(origin,end)>-12.4 and max(origin,end)<12.4


def check_pulse_dispatch(onset,elapsed,pending=False,active=False):
 if not all(math.isfinite(x) for x in (onset,elapsed)) or elapsed<onset or elapsed-onset>.02 or pending or active:
  raise RuntimeError('Missed/busy planned pulse; no late catch-up')


def pair_pulse_plan(protocol, torque):
 # The modal input has no duration option: keep its first spectral zero at
 # 100 Hz and retain 5.44 s after the nominal last falling edge.
 if not math.isfinite(torque) or abs(torque)>.3:
  raise ValueError('pair-pulse-torque must be finite and within +/-0.3 Nm')
 if protocol=='modal_probe':
  if torque<=0:raise ValueError('modal_probe requires pair-pulse-torque in (0,0.3] Nm')
  return [(.5,.01,torque),(2.,.01,-torque)]
 if protocol=='sliding_modal_probe':
  if torque<0:raise ValueError('sliding_modal_probe pair-pulse-torque must be in [0,0.3] Nm')
  return [(1.,.01,torque),(2.5,.01,-torque)] if torque else []
 if torque==0:return []
 if protocol=='stiffness_probe':return [(.2,.1,torque),(.6,.1,-torque)]
 if protocol=='sweep':return [(.5,.15,torque),(1.5,.15,-torque)]
 raise ValueError('Pair pulse requires sweep, stiffness_probe or modal_probe')


def torque_probe(t, amplitude):
 if not math.isfinite(amplitude) or not 0<amplitude<=1.2:raise ValueError('Torque probe amplitude must be in (0,1.2] Nm')
 for start,sign in ((.5,1.),(2.,-1.)):
  if start<=t<start+.4:return sign*amplitude*(1-math.cos(2*math.pi*(t-start)/.4))/2
 return 0.


def required_driver_bandwidth(value):
 if not math.isfinite(value) or not 0 < value < 500:
  raise ValueError('driver-bandwidth must be finite and in (0,500) Hz')
 encoded=struct.unpack('<f',struct.pack('<f',value))[0]
 if not 0 < encoded < 500:
  raise ValueError('driver-bandwidth float32 must be in (0,500) Hz')
 return encoded


def decode_bandwidth_result(state,address,raw):
 """Only a matching independently confirmed address-32 read is a bandwidth."""
 if state==0:return None  # MotorReply.PENDING; queued is not confirmation.
 if state!=1 or address!=32:
  raise ValueError('V_BW register 32 read was not independently confirmed')
 value=struct.unpack('<f',struct.pack('<I',raw))[0]
 if not math.isfinite(value):raise ValueError('Non-finite V_BW readback')
 return value

def main():
 script_source=Path(__file__).read_bytes();script_sha256=hashlib.sha256(script_source).hexdigest()
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--execute',action='store_true');p.add_argument('--output',type=Path,required=True)
 p.add_argument('--stream-binary',type=Path,required=True,help='Explicit CMake-built rig_stream executable')
 p.add_argument('--driver-torque-amplitude',type=float,default=0.,help='Research torque_probe: smooth opposite C torque pulses, (0,1.2] Nm, C kp=kd=0')
 p.add_argument('--spring-high-frequency-ratio',type=float,default=1.,help='Require this read-only controller spring response;1 means unshaped')
 p.add_argument('--spring-transition-time',type=float,default=.04,help='Require this read-only controller spring time constant in seconds')
 p.add_argument('--common-velocity-high-frequency-ratio',type=float,default=None,help='Explicitly require this fixed common velocity shelf ratio; omit only for an unshaped controller')
 p.add_argument('--common-velocity-transition-time',type=float,default=None,help='Explicit common velocity shelf time in seconds; must accompany its ratio')
 p.add_argument('--pair-pulse-torque',type=float,default=0.,help='Research only: two opposite B torque pulses with zero C P/D; abs(torque)<=0.3 Nm')
 p.add_argument('--startup-position-window',action='store_true',help='Research opt-in: continuous position evidence for stationary preparation; controller START checks remain unchanged')
 p.add_argument('--bilateral-bandwidth',type=float,default=100.,help='Required existing A/B controller V_BW setting; read only, default 100 Hz')
 p.add_argument('--driver-bandwidth',type=float,default=100.,help='Required C/id3 RAM V_BW readback in Hz; read only, default 100')
 p.add_argument('--driver-kp',type=float,default=20.,help='C/id3 native MIT position gain, [0,500], default 20')
 p.add_argument('--driver-kd',type=float,default=.6,help='C/id3 native MIT velocity gain, [0,5], default .6')
 p.add_argument('--extra-viscous-a',type=float,default=None,help='Finite nonnegative A viscosity assistance; restored after confirmed STOP')
 p.add_argument('--friction-fraction',type=float,default=None,help='Friction assistance fraction [0,1] for this trial; restored after confirmed STOP')
 p.add_argument('--protocol',choices=['sweep','release','long_variable','long_variable_pilot','stiffness_probe','torque_probe','modal_probe','sliding_modal_probe'],default='sweep')
 p.add_argument('--direction',type=int,choices=[-1,1],default=None,help='sliding_modal_probe only: declared C motion direction; default +1')
 p.add_argument('--release-plateau',type=float,default=.6,help='Release constant-speed preparation in seconds, [0.6,5]; nondefault is a separate v3 cohort, with unchanged acceptance criteria')
 p.add_argument('--condition',choices=['passive','bilateral_no_friction','bilateral_friction','unilateral_friction'],required=True)
 p.add_argument('--speed',type=float,required=True)
 for legacy in ('speed','torque','travel'):
  p.add_argument('--'+legacy+'-guard',type=float,default=None,help='Deprecated: recorded as ignored; never stops motion')
 args=p.parse_args()
 if args.direction is not None and args.protocol!='sliding_modal_probe':p.error('direction option requires sliding_modal_probe')
 args.direction=1 if args.direction is None else args.direction
 if args.protocol=='sliding_modal_probe' and not all(any(x==name or x.startswith(name+'=') for x in sys.argv[1:]) for name in ('--driver-kp','--driver-kd')):p.error('sliding_modal_probe requires explicit driver-kp and driver-kd')
 try:verify_spring_response({'spring_high_frequency_ratio':args.spring_high_frequency_ratio,
  'spring_transition_time':args.spring_transition_time},args.spring_high_frequency_ratio,args.spring_transition_time)
 except ValueError as exc:p.error(str(exc))
 try:verify_common_velocity_response({'common_velocity_high_frequency_ratio':args.common_velocity_high_frequency_ratio,
  'common_velocity_transition_time':args.common_velocity_transition_time},args.common_velocity_high_frequency_ratio,args.common_velocity_transition_time)
 except ValueError as exc:p.error(str(exc))
 if args.common_velocity_high_frequency_ratio is not None and args.common_velocity_high_frequency_ratio<1 and args.condition not in ('bilateral_no_friction','bilateral_friction'):
  p.error('Enabled common velocity response requires a bilateral condition')
 try:trial_settings=condition_settings(args.condition,args.extra_viscous_a,args.friction_fraction)
 except ValueError as exc:p.error(str(exc))
 if args.protocol=='torque_probe':
  if args.driver_kp!=0 or args.driver_kd!=0 or args.condition=='passive':p.error('torque_probe requires bilateral control and C kp=kd=0')
  try:torque_probe(0.,args.driver_torque_amplitude)
  except ValueError as exc:p.error(str(exc))
 elif args.driver_torque_amplitude!=0:p.error('driver-torque-amplitude requires torque_probe')
 try:pulse_plan=pair_pulse_plan(args.protocol,args.pair_pulse_torque)
 except ValueError as exc:p.error(str(exc))
 if pulse_plan and args.protocol!='sliding_modal_probe' and (args.condition=='passive' or args.driver_kp!=0 or args.driver_kd!=0):p.error('Pair pulse requires bilateral control and C kp=kd=0')
 if args.protocol in ('modal_probe','sliding_modal_probe') and args.condition not in ('bilateral_no_friction','bilateral_friction'):p.error('modal probes require bilateral coupling')
 long_mode=args.protocol in ('long_variable','long_variable_pilot')
 args.output=args.output.expanduser().resolve();args.stream_binary=args.stream_binary.expanduser().resolve()
 try:
  required_driver_bandwidth(args.driver_bandwidth)
  required_driver_bandwidth(args.bilateral_bandwidth)
 except ValueError as exc:p.error(str(exc))
 ignored={name:getattr(args,name+'_guard') for name in ('speed','torque','travel') if getattr(args,name+'_guard') is not None}
 if not all(math.isfinite(x) for x in ignored.values()):p.error('Ignored legacy metadata must still be finite')
 if not math.isfinite(args.speed) or args.speed<=0:p.error('Positive finite trajectory speed required')
 if not math.isfinite(args.driver_kp) or not 0<=args.driver_kp<=500 or not math.isfinite(args.driver_kd) or not 0<=args.driver_kd<=5:p.error('Native MIT kp must be 0..500 and kd 0..5')
 if (args.protocol=='release' or long_mode) and args.condition=='passive':p.error('Release/long_variable requires A/B bilateral control')
 if long_mode and args.speed!=13.2:p.error('long_variable requires --speed 13.2; its six levels are fixed')
 try:g=geometry(args.speed,args.protocol,args.release_plateau)
 except ValueError as exc:p.error(str(exc))
 if args.protocol=='sliding_modal_probe':g.update(driver_direction=args.direction,signed_distance=args.direction*g['distance'],relative_position_min=min(0.,args.direction*g['distance']),relative_position_max=max(0.,args.direction*g['distance']))
 if args.output.exists() or not args.output.parent.is_dir():p.error('New output path with existing parent required')
 if not args.execute:print(json.dumps(dict(plan=vars(args)|{'output':str(args.output),'stream_binary':str(args.stream_binary)},controller_settings=trial_settings,geometry=g,research_pair_pulse_plan=pulse_plan,ignored_legacy_guard_options=ignored)));return
 sources=[HERE/'run_trial.py',HERE/'position_stationarity.py',HERE/'start_preparation.py',HERE/'startup_guard.py',HERE/'capability_handshake.py',HERE/'record_only.py',HERE/'stop_guard.py',HERE/'native_stream/stream.cpp',HERE/'native_stream/CMakeLists.txt',HERE/'native_stream/build_info.hpp.in']
 if long_mode:sources.extend(HERE/name for name in ['long_protocol.py','long_metrics.py','long_audit_core.py','long_wire_audit.py','score_long.py','score_trials.py'])
 if args.protocol=='release':sources.extend(HERE/name for name in ['score_release.py','score_trials.py'])
 source_snapshots={source:(script_source if source==Path(__file__).resolve() else source.read_bytes()) for source in sources}
 if long_mode and shutil.disk_usage(args.output.parent).free<4*1024**3:p.error('long_variable recording requires at least 4 GiB free disk space')
 if not args.stream_binary.is_file() or not os.access(args.stream_binary,os.X_OK):p.error('stream-binary must be an executable file')
 # This query exits before ROS initialization in the supplied C++ program.
 build_query=subprocess.run([str(args.stream_binary),'--build-info'],capture_output=True,text=True,timeout=5,check=True)
 build_info=json.loads(build_query.stdout)
 expected_source=hashlib.sha256((HERE/'native_stream/stream.cpp').read_bytes()).hexdigest()
 expected_cmake=hashlib.sha256((HERE/'native_stream/CMakeLists.txt').read_bytes()).hexdigest()
 if build_info.get('source_sha256')!=expected_source or build_info.get('cmake_sha256')!=expected_cmake:p.error('Native sender build does not match these source/CMake files; rebuild it')
 stream_binary_hash=hashlib.sha256(args.stream_binary.read_bytes()).hexdigest()
 sys.path[:0]=[str(W/'src/dm_motor_control')]
 import rclpy
 from rclpy.node import Node
 from rclpy.parameter import Parameter
 from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
 from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorRequest,BilateralState
 from dm_motor_interfaces.srv import BilateralControl,BilateralDisturbance
 from dm_motor_control.topic_client import motor_topics
 from rcl_interfaces.srv import GetParameters,SetParametersAtomically
 from rcl_interfaces.msg import Parameter as ParameterMessage
 from can_bus.msg import Status
 from rosidl_runtime_py.convert import message_to_ordereddict as convert
 args.output.mkdir();rclpy.init();n=Node('physical_three_motor_drag',start_parameter_services=False);parent_launched=time.monotonic()
 s={};fb={};arrival={};origins={};topics={};caps={};bus=[None];bilateral=[None];sub=[]
 logs={k:[] for k in ['events']}
 hist={a:deque(maxlen=64) for a in [1,2,3]}
 class RowLog:
  def __init__(self,name):self.stream=(args.output/(name+'.jsonl')).open('x')
  def append(self,row):self.stream.write(json.dumps(row,allow_nan=False)+'\n')
  def close(self):self.stream.close()
 logs={name:RowLog(name) for name in logs}
 q=QoSProfile(depth=4,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
 def state(a,m):
  s[a]=m;arrival['s'+str(a)]=time.monotonic()
 def feedback(a,m):
  fb[a]=m;arrival['f'+str(a)]=time.monotonic();hist[a].append((m.receive_time,m.position))
 def follow(m):
  bilateral[0]=m;arrival['bilateral']=time.monotonic()
 def bus_state(m):bus[0]=m;arrival['bus']=time.monotonic()
 for a in [1,2,3]:
  topics[a]=motor_topics(n,f'/motor_{a}')
  sub.append(n.create_subscription(MotorState,f'/motor_{a}/state',lambda m,a=a:state(a,m),q))
  sub.append(n.create_subscription(MotorFeedback,f'/motor_{a}/feedback',lambda m,a=a:feedback(a,m),q))

 sub.append(n.create_subscription(BilateralState,'/bilateral_control/state',follow,q));sub.append(n.create_subscription(Status,'/can/main/status',bus_state,q))

 operator=n.create_client(BilateralControl,'/bilateral_control/operator_control')
 disturbance_client=n.create_client(BilateralDisturbance,'/bilateral_control/disturbance')
 pulse_pending=None;pulse_expected=None;pulse_sent=None;pulse_records=[];pulse_index=0;pulse_duration=0.
 get=n.create_client(GetParameters,'/bilateral_control/get_parameters');setp=n.create_client(SetParametersAtomically,'/bilateral_control/set_parameters_atomically')
 recorder=None;recorder_ready=False;recorder_buffer=b'';recorder_log=None;recorder_result=None
 stream=None;stream_ready=False;stream_started=None;stream_done=None;stream_buffer=b'';stream_log=None;stream_source='rig_stream_'+uuid.uuid4().hex
 session='three_rig_'+uuid.uuid4().hex;heartbeat=False;pending=None;last_hb=0.;last_hb_send=0.
 monitor=None;monitor_buffer=b'';monitor_ready=False;monitor_armed=False;monitor_result=None;monitor_stopping=False;monitor_sequence=0;monitor_ping=0.;monitor_log=None
 startup_stage='prestart';guard_enabled=False;controller_source=None;idle_command_count=None;stream_launched=None;start_deadline=None;changed_names=[];bilateral_requested=False;operator_stop=False;neutral_ok=False;cleanup_sequence=0;mechanical_deviation=0.;common_velocity_readback=None
 def monitor_send(kind,**values):
  nonlocal monitor_sequence,monitor_ping
  monitor_sequence+=1;stamp=time.monotonic()
  os.write(monitor.stdin.fileno(),(json.dumps(dict(type=kind,seq=monitor_sequence,sent_time=stamp,**values))+'\n').encode());monitor_ping=stamp
 def monitor_poll(enforce=True):
  nonlocal monitor_buffer,monitor_ready,monitor_armed,monitor_result,monitor_stopping
  if monitor is None:return
  try:
   while True:
    chunk=os.read(monitor.stdout.fileno(),65536)
    if not chunk:break
    monitor_buffer+=chunk
  except BlockingIOError:pass
  while b'\n' in monitor_buffer:
   line,monitor_buffer=monitor_buffer.split(b'\n',1)
   item=json.loads(line);logs['events'].append(dict(event='GUARD',time=time.monotonic(),message=item))
   kind=item.get('type')
   if kind=='READY':monitor_ready=True
   elif kind=='ARMED':monitor_armed=True
   elif kind in ('STOPPING','NEUTRALIZING'):monitor_stopping=True
   elif kind=='RESULT':monitor_result=item
  if enforce:
   if monitor_stopping or monitor_result is not None:raise RuntimeError('Independent monitor withdrew experiment output')
   if monitor.poll() is not None:raise RuntimeError('Independent guard exited before FINISH')
   if monitor_armed and time.monotonic()-monitor_ping>.04:monitor_send('PING')
 def stream_poll(enforce=True):
  nonlocal stream_buffer,stream_ready,stream_started,stream_done
  if stream is None:return
  try:
   while True:
    chunk=os.read(stream.stdout.fileno(),65536)
    if not chunk:break
    stream_buffer+=chunk
  except BlockingIOError:pass
  while b'\n' in stream_buffer:
   line,stream_buffer=stream_buffer.split(b'\n',1);item=json.loads(line);logs['events'].append(dict(event='NATIVE_STREAM',time=time.monotonic(),message=item))
   if item.get('type')=='READY':stream_ready=True
   elif item.get('type')=='START':stream_started=item['started']
   elif item.get('type')=='DONE':stream_done=item
  if enforce and ((stream_done is not None and not stream_done['success']) or (stream.poll() is not None and stream_done is None)):
   raise RuntimeError('Native target stream failed')
 def recorder_poll(enforce=True):
  nonlocal recorder_buffer,recorder_ready
  if recorder is None:return
  try:
   while True:
    chunk=os.read(recorder.stdout.fileno(),65536)
    if not chunk:break
    recorder_buffer+=chunk
  except BlockingIOError:pass
  while b'\n' in recorder_buffer:
   line,recorder_buffer=recorder_buffer.split(b'\n',1);item=json.loads(line)
   if item.get('type')=='READY':recorder_ready=True
  if enforce and recorder.poll() is not None:raise RuntimeError('Read-only recorder exited unexpectedly')
 def request(operation):
  req=BilateralControl.Request(operation=operation,session=session,valid_for=.3);req.header.stamp=n.get_clock().now().to_msg();return req
 def pump():
  nonlocal pending,last_hb,last_hb_send,pulse_pending
  rclpy.spin_once(n,timeout_sec=.0005);now=time.monotonic();monitor_poll();stream_poll();recorder_poll()
  if heartbeat:
   if pending is not None:
    if pending.done():
     reply=pending.result()
     if not reply.success:raise RuntimeError('Heartbeat rejected: '+reply.message)
     pending=None;last_hb=now
    elif now-last_hb_send>.3:raise RuntimeError('Heartbeat response timeout')
   if pending is None and now-last_hb_send>.1:
    pending=operator.call_async(request(BilateralControl.Request.HEARTBEAT));last_hb_send=now
  if pulse_pending is not None:
   if pulse_pending.done():
    reply=pulse_pending.result();pulse_pending=None
    row=dict(event='RESEARCH_PAIR_PULSE_REPLY',time=now,reply=convert(reply));logs['events'].append(row);pulse_records.append(row)
    if not reply.success or reply.disturbance_id!=pulse_expected[2]:raise RuntimeError('Pair pulse rejected or unexpected identity')
   elif now-pulse_sent>.3:raise TimeoutError('Pair pulse outcome unknown; never retry')
  if start_deadline is not None and stream_started is None:check_deadline(start_deadline,time.monotonic())
  if guard_enabled:guard()
 def wait(pred,timeout=2.):
  until=time.monotonic()+timeout
  while time.monotonic()<until:
   pump()
   if pred():return
  raise TimeoutError('ROS response/discovery timeout')
 def future(client,req,timeout=2.):
  wait(client.service_is_ready,3.);f=client.call_async(req);wait(f.done,timeout);return f.result()
 def call(a,kind,req,before_send=None,deadline=None):
  def available(limit):
   if deadline is None:return limit
   remaining=deadline-time.monotonic()
   if remaining<=0:raise TimeoutError(CAPABILITY_DEADLINE_ERROR)
   return min(limit,remaining)
  ep=topics[a].endpoint(kind);wait(ep.is_ready,available(8.))
  if before_send is not None:before_send()
  available(2.)
  f=ep.call_async(req);wait(f.done,available(2.))
  available(2.)
  reply=f.result()
  if not reply.success:raise RuntimeError(reply.message)
  return reply
 def read_config():
  reply=future(get,GetParameters.Request(names=list(FIELDS)))
  if len(reply.values)!=len(FIELDS):raise RuntimeError('Incomplete parameter response')
  return {name:Parameter.from_parameter_msg(ParameterMessage(name=name,value=value)).value for name,value in zip(FIELDS,reply.values)}
 def set_trial_settings(values):
  reply=future(setp,SetParametersAtomically.Request(parameters=[Parameter(name,value=value).to_parameter_msg() for name,value in values.items()]))
  if not reply.result.successful:raise RuntimeError('Parameter rejected: '+reply.result.reason)
 def guard(active=False,stage=None):
  nonlocal mechanical_deviation
  now=time.monotonic();b=bilateral[0]
  if not bus[0].ready or now-arrival['bus']>.2 or now-arrival['bilateral']>.2:raise RuntimeError('Stale bus/controller status')
  if started is not None and now>=started+g['duration']:stage='finishing'
  check_stage(b,s,stage=stage or ('active' if active else startup_stage),passive=args.condition=='passive',
   controller_source=controller_source,driver_source=stream_source,enable_source=topics[3].client_id,idle_command_count=idle_command_count,allowed_disturbance=pulse_expected)
  if pulse_expected is not None and b.disturbance_active and now>pulse_sent+pulse_duration+.06:raise RuntimeError('Declared pair pulse deadline exceeded')
  for a in [1,2,3]:
   z,f=s[a],fb[a]
   if not (z.ready and z.absolute_position_valid and not z.simulated and z.motor_id==a and z.mode==1 and not z.host_fault and not z.device_fault and not z.task_active and 0<=now-f.receive_time<.08 and 0<=now-z.feedback_receive_time<.08 and now-arrival['s'+str(a)]<.08 and now-arrival['f'+str(a)]<.08):raise RuntimeError(f'Axis {a} not fresh/ready: '+z.error)
   if not all(math.isfinite(value) for value in (f.position,f.velocity,f.torque,z.position,z.velocity)):raise RuntimeError(f'Axis {a} nonfinite observation')
   if z.rejected_commands!=rejected_baseline[a]:raise RuntimeError(f'Axis {a} command rejection')
  common=min(fb[1].receive_time,fb[3].receive_time)
  def aligned(a):
   rr=list(hist[a]);pairs=[(x,y) for x,y in zip(rr,rr[1:]) if x[0]<=common<=y[0] and y[0]>x[0]]
   if not pairs:
    if rr and abs(rr[-1][0]-common)<1e-8:return rr[-1][1]
    raise RuntimeError('No common-time mechanical observation')
   x,y=pairs[-1];return x[1]+(y[1]-x[1])*(common-x[0])/(y[0]-x[0])
  if now-common>.02:raise RuntimeError('Mechanical pair age >20ms')
  mechanical_deviation=max(mechanical_deviation,abs((aligned(1)-origins[1])+(aligned(3)-origins[3])))
 def read_driver_bandwidth():
  guard()
  queued=call(3,'registers',MotorRequest(write=False,addresses=[32],raw_values=[]))
  logs['events'].append(dict(event='READ_ONLY_C_V_BW_QUEUED',time=time.monotonic(),reply=convert(queued)))
  if len(queued.operation_ids)!=1 or queued.operation_ids[0]<=0:raise RuntimeError('V_BW read requires exactly one new operation ID')
  operation_id=queued.operation_ids[0];driver_bandwidth['operation_id']=operation_id
  deadline=time.monotonic()+2.
  while time.monotonic()<deadline:
   guard()
   reply=call(3,'get_operation',MotorRequest(operation_id=operation_id))
   logs['events'].append(dict(event='READ_ONLY_C_V_BW_RESULT',time=time.monotonic(),operation_id=operation_id,reply=convert(reply)))
   # TopicEndpoint matches this request/reply by client_id and request_id.
   # OPERATION_RESULT does not echo operation_id in the current driver.
   actual=decode_bandwidth_result(reply.state,reply.address,reply.raw_value)
   if actual is not None:
    driver_bandwidth.update(actual=actual,raw_value=reply.raw_value,confirmed_time=time.monotonic())
    if actual!=required_driver_bandwidth(args.driver_bandwidth):raise RuntimeError(f'Actual C V_BW={actual} differs from required {args.driver_bandwidth} Hz')
    driver_bandwidth['verified']=True
    return
   pause_until=time.monotonic()+.03;wait(lambda:time.monotonic()>=pause_until,.1)
  raise TimeoutError('C V_BW readback confirmation timeout')
 position_stationarity_fence=[None]
 def stationary_test():
  return position_stationarity(hist,time.monotonic(),position_stationarity_fence[0])['qualified']
 def raw_stationary_now():
  return all(abs(value)<.05 for a in [1,2] for value in (s[a].velocity,fb[a].velocity))
 def stationary_start_observation(after):
  position_stationarity_fence[0]=after
  guard(stage='prestart')  # A confirmed stationary rejection must still be all-disabled.
  if after is not None and not (arrival['bilateral']>after and all(
   arrival['s'+str(a)]>after and arrival['f'+str(a)]>after and
   s[a].feedback_receive_time>after and fb[a].receive_time>after for a in [1,2])):
   return None
  return tuple(value for a in [1,2] for value in (s[a].velocity,fb[a].velocity))
 def submit_prepared_start(deadline):
  nonlocal bilateral_requested
  if not operator.service_is_ready():raise RuntimeError('Bilateral START service unavailable')
  if time.monotonic()>=deadline:raise TimeoutError('Pre-enable START deadline reached before request')
  req=request(BilateralControl.Request.START)
  if time.monotonic()>=deadline:raise TimeoutError('Pre-enable START deadline reached before publish')
  if args.startup_position_window:
   evidence=position_stationarity(hist,time.monotonic(),position_stationarity_fence[0])
   logs['events'].append(dict(event='RESEARCH_POSITION_STATIONARY_EVIDENCE',time=time.monotonic(),**evidence))
   if not evidence['qualified']:raise RuntimeError('Position stationary evidence no longer valid before START')
  if monitor is not None:monitor_send('BILATERAL')
  bilateral_requested=True
  return operator.call_async(req)
 def submit_native_prepared_start(deadline):
  nonlocal startup_stage
  deadline=min(deadline,start_deadline) if start_deadline is not None else deadline
  startup_stage='ab_starting'
  return submit_prepared_start(deadline)
 def startup_clock():
  now=time.monotonic();check_deadline(start_deadline,now);return now
 def require_native_window():
  if not native_ready(args.protocol,stream_launched,time.monotonic()):raise RuntimeError('Native discovery interval is incomplete')
 seq=0
 driver_bandwidth=dict(required=args.driver_bandwidth,actual=None,verified=False,register_address=32,operation_id=None,read_only=True)
 error='';stop_ok=False;restored=False;changed=False;config={};effective={};started=None;rejected_baseline={};stop_elapsed=None;input_hashes={}
 def interrupted(sig,_frame):
  nonlocal operator_stop
  operator_stop=sig==signal.SIGINT
  raise KeyboardInterrupt('Operator STOP' if operator_stop else 'Process terminated')
 previous={sig:signal.signal(sig,interrupted) for sig in [signal.SIGINT,signal.SIGTERM]}
 try:
  source_hashes={}
  for source in sources:
   data=source_snapshots[source];relative=source.relative_to(HERE);destination=args.output/'sources'/relative
   destination.parent.mkdir(exist_ok=True,parents=True)
   with destination.open('xb') as copied:copied.write(data)
   source_hashes[str(relative)]=hashlib.sha256(data).hexdigest()
  with (args.output/'provenance.json').open('x') as out:
   json.dump(dict(source_hashes=source_hashes,stream_binary=str(args.stream_binary),stream_binary_sha256=stream_binary_hash,embedded_build_info=build_info),out,indent=2);out.write('\n')
  wait(lambda:len(s)==3 and len(fb)==3 and bilateral[0] is not None and bus[0] is not None,8.)
  wait(lambda:all(n.count_publishers(f'/motor_{a}/control_result')>0 and topics[a].commands.get_subscription_count()>0 for a in [1,2,3]),8.)
  # Discovery is asynchronous in both directions. Only this read-only request may retry.
  discovery_settle=discovery_deadline(parent_launched,time.monotonic())
  wait(lambda:time.monotonic()>=discovery_settle,discovery_settle-time.monotonic()+.5)
  caps={str(a):reply for a,reply in read_capabilities((1,2,3),
   lambda axis,deadline:convert(call(axis,'get_capabilities',MotorRequest(),deadline=deadline)),
   pump,time.monotonic,logs['events'].append).items()}

  config=read_config()
  verify_spring_response(config,args.spring_high_frequency_ratio,args.spring_transition_time)
  common_velocity_readback=verify_common_velocity_response(config,args.common_velocity_high_frequency_ratio,args.common_velocity_transition_time)
  for key in ['system_parameters_file','config_file']:
   source=Path(config[key]).expanduser().resolve();data=source.read_bytes()
   input_hashes[key]=dict(path=str(source),sha256=hashlib.sha256(data).hexdigest())
   with (args.output/(key+'.yaml')).open('xb') as copied:copied.write(data)
  if config['control_mode']!='differential_torque' or config['rate']!=500. or config['required_velocity_bandwidth']!=args.bilateral_bandwidth:raise RuntimeError('Unexpected controller mode/rate/bandwidth')
  if config['coupling_mode'] not in ('bilateral','a_leads_b'):raise RuntimeError('Controller coupling_mode unavailable or invalid')
  c=caps['3']['configuration']
  if not 0<c['watchdog_timeout']<=.1+1e-9 or not 0<c['command_timeout']<=.12+1e-9:raise RuntimeError('Driver3 watchdog/command validity incompatible with requested stream')
  if args.driver_kp>s[3].kp_limit or args.driver_kd>s[3].kd_limit or args.speed>s[3].vmax:raise RuntimeError('Requested C target exceeds actual MIT capabilities')
  # Parameter responses and hashing/copying files can leave valid callback
  # caches older than the unchanged 20 ms mechanical observation guard.
  wait_fresh_observations(lambda fence,now:observations_after_fence(s,fb,arrival,bilateral[0],bus[0],
   fence=fence,now=now),pump,time.monotonic,logs['events'].append)
  origins={a:fb[a].position for a in [1,2,3]};rejected_baseline={a:s[a].rejected_commands for a in [1,2,3]}
  controller_source=bilateral[0].controller_source;idle_command_count=bilateral[0].command_count;guard_enabled=True;guard()
  if s[3].direction!=1. or s[3].software_offset!=0. or s[3].pmax!=12.5 or s[3].vmax!=50. or s[3].tmax!=10.:raise RuntimeError('Third-axis identity/mapping differs')
  if args.protocol=='sliding_modal_probe':
   if not valid_driver_envelope(origins[3],g['distance'],args.direction):raise RuntimeError('Third-axis MIT position envelope exceeded; park first')
  elif args.protocol not in ('torque_probe','modal_probe') and not (-12.4<origins[3]<origins[3]+g['distance']<12.4):raise RuntimeError('Third-axis MIT position envelope exceeded; park first')
  if long_mode:LongProtocol(pilot=args.protocol=='long_variable_pilot').validate_origin(origins[3])
  read_driver_bandwidth()
  if pulse_plan:wait(disturbance_client.service_is_ready,3.)
  if args.condition!='passive':
   changed_names=[name for name,value in trial_settings.items() if config[name]!=value]
   if changed_names:
    changed=True;set_trial_settings(trial_settings)
   effective=read_config()
   if any(effective[name]!=value for name,value in trial_settings.items()):raise RuntimeError('Effective trial settings not confirmed')
  else:effective=dict(config)
  common_velocity_readback=verify_common_velocity_response(effective,args.common_velocity_high_frequency_ratio,args.common_velocity_transition_time)
  # Slow graph/capability/configuration work finishes before the bounded recorder.
  recorder_log=(args.output/'recorder.log').open('x')
  recorder_args=[sys.executable,str(Path(__file__).with_name('record_only.py')),'--output',str(args.output)]
  if long_mode:recorder_args+=['--protocol',args.protocol]
  recorder=subprocess.Popen(recorder_args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=recorder_log,start_new_session=True)
  os.set_blocking(recorder.stdout.fileno(),False)
  (args.output/'recorder-process.json').write_text(json.dumps(dict(pid=recorder.pid,start_ticks=Path(f'/proc/{recorder.pid}/stat').read_text().split()[21]))+'\n')
  wait(lambda:recorder_ready,8.)
  guard_config=dict(schema=2,axes=[dict(namespace=f'/motor_{a}',motor_id=a,origin=origins[a],sources=[topics[a].client_id]+([stream_source] if a==3 else [])) for a in [1,2,3]],bilateral_namespace='/bilateral_control',session=session,motion_duration_s=g['duration'],max_total_duration_s=g['duration']+14.,result_path=str((args.output/'guard-result.json').resolve()))
  if long_mode:guard_config['protocol']=args.protocol
  guard_path=args.output/'guard-config.json';guard_path.write_text(json.dumps(guard_config,indent=2)+'\n')
  monitor_log=(args.output/'guard.log').open('x')
  monitor=subprocess.Popen([sys.executable,str(Path(__file__).with_name('stop_guard.py')),'--execute','--config',str(guard_path)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=monitor_log,start_new_session=True)
  os.set_blocking(monitor.stdout.fileno(),False);os.set_blocking(monitor.stdin.fileno(),False)
  (args.output/'guard-process.json').write_text(json.dumps(dict(pid=monitor.pid,start_ticks=Path(f'/proc/{monitor.pid}/stat').read_text().split()[21]))+'\n')
  wait(lambda:monitor_ready,8.);monitor_send('ARM');wait(lambda:monitor_armed,1.)
  stream_program=args.stream_binary
  if hashlib.sha256(stream_program.read_bytes()).hexdigest()!=stream_binary_hash:raise RuntimeError('Native sender changed after build verification')
  stream_log=(args.output/'native-stream.log').open('x')
  stream_args=[str(stream_program),str(0. if args.protocol in ('torque_probe','modal_probe') else origins[3]),str(args.speed),str(args.driver_kp),str(args.driver_kd),stream_source,str(args.output/'commands.jsonl'),str(args.output/'stream-result.json'),'--protocol',args.protocol]
  if args.protocol=='sliding_modal_probe':stream_args+=['--direction',str(args.direction)]
  if args.protocol=='torque_probe':stream_args+=['--torque-amplitude',str(args.driver_torque_amplitude)]
  if args.protocol=='release':stream_args+=['--release-plateau',str(args.release_plateau)]
  if long_mode:stream_args+=['--log-buffer-bytes',str(LONG_BUFFER_BYTES)]
  stream_launched=time.monotonic();start_deadline=native_deadline(args.protocol,stream_launched)
  stream=subprocess.Popen(stream_args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stream_log,start_new_session=True)
  os.set_blocking(stream.stdout.fileno(),False)
  (args.output/'stream-process.json').write_text(json.dumps(dict(pid=stream.pid,launched=stream_launched,start_ticks=Path(f'/proc/{stream.pid}/stat').read_text().split()[21],executable_sha256=hashlib.sha256(stream_program.read_bytes()).hexdigest()))+'\n')
  wait(lambda:stream_ready,8.)
  if args.protocol in ('sweep','stiffness_probe','torque_probe','modal_probe','sliding_modal_probe'):wait(lambda:native_ready(args.protocol,stream_launched,time.monotonic()),max(.001,start_deadline-time.monotonic()))
  require_native_window();logs['events'].append(dict(event='NATIVE_DISCOVERY_SETTLED',time=time.monotonic(),launched=stream_launched,deadline=start_deadline))
  if args.condition!='passive':
   # A zero fraction disables all assistance, including extra viscosity, even
   # while the configured switch remains enabled. Match the node's ACTIVE flag.
   desired=bool(effective['friction_compensation_enabled'] and effective['friction_compensation_fraction']>0)
   prepare_start(stationary_start_observation,submit_native_prepared_start,pump,startup_clock,logs['events'].append,stationary_test if args.startup_position_window else None,raw_stationary_now if args.startup_position_window else None)
   heartbeat=True;last_hb_send=time.monotonic()
   wait(lambda:bilateral[0].phase==BilateralState.ACTIVE and bilateral[0].quality==BilateralState.NORMAL and bilateral[0].recovery_scale==1. and all(s[a].phase==2 and s[a].status==1 and s[a].active_source==controller_source and s[a].target_active for a in [1,2]),4.)
   startup_stage='ab_active'
   if not bilateral[0].velocity_bandwidth_verified:raise RuntimeError('Required bandwidth not freshly verified')
   wait(lambda:bilateral[0].compensation_active==desired,.5)
  require_native_window();startup_stage='c_enabling'
  logs['events'].append(dict(event='C_ENABLE_REQUEST',time=time.monotonic(),client_id=topics[3].client_id))
  call(3,'operation',MotorRequest(operation=MotorRequest.ENABLE),before_send=require_native_window);wait(lambda:s[3].phase==2,.5)
  require_native_window()
  stream.stdin.write(b'GO\n');stream.stdin.flush();wait(lambda:stream_started is not None,1.);started=stream_started
  monitor_send('RUNNING',started=started)
  wait(lambda:s[3].active_source==stream_source and s[3].target_active and s[3].feedback_receive_time>started,.08)
  startup_stage='active'
  while stream_done is None:
   pump();seq=int((time.monotonic()-started)/.002)
   if pulse_index<len(pulse_plan) and time.monotonic()-started>=pulse_plan[pulse_index][0]:
    onset,pulse_duration,pulse_torque=pulse_plan[pulse_index]
    check_pulse_dispatch(onset,time.monotonic()-started,pulse_pending is not None,bilateral[0].disturbance_active)
    pulse_expected=(1,pulse_torque,bilateral[0].disturbance_id+1)
    req=BilateralDisturbance.Request(session=session,valid_for=.1,axis=1,torque=pulse_torque,duration=pulse_duration);req.header.stamp=n.get_clock().now().to_msg()
    pulse_sent=time.monotonic();pulse_pending=disturbance_client.call_async(req);pulse_index+=1
    row=dict(event='RESEARCH_PAIR_PULSE_REQUEST',time=pulse_sent,planned_onset=onset,elapsed=pulse_sent-started,expected_id=pulse_expected[2],torque=pulse_torque,duration=pulse_duration,axis=2);logs['events'].append(row);pulse_records.append(row)
   if time.monotonic()-started>g['duration']+.3:raise RuntimeError('Native trajectory completion timeout')
   if stream_done is None:guard(True)
  guard(True)
  if pulse_index!=len(pulse_plan) or pulse_pending is not None:raise RuntimeError('Planned pulses not fully acknowledged')
 except BaseException as exc:error=repr(exc)
 finally:
  heartbeat=False;guard_enabled=False;start_deadline=None
  completed=not error and stream_done is not None and stream_done.get('success') is True and started is not None and time.monotonic()-started>=g['duration']
  stopping=completed or operator_stop
  if not stopping and not error:error='Planned trajectory did not complete successfully'
  # Retire the producer first; an old live sender must not overwrite neutral.
  if stream is not None:
   if stream.poll() is None:stream.send_signal(signal.SIGTERM)
   try:stream.wait(timeout=1.)
   except subprocess.TimeoutExpired:error+='; native target stream failed to exit'
   stream_poll(False);stream.stdin.close();stream.stdout.close();stream_log.close();stream=None
  fence=time.monotonic();stop_counts={a:fb[a].feedback_count for a in fb};until=fence+(5 if stopping else 2);last=0.;last_control=0.;pending_cleanup=None
  if monitor is not None and monitor.poll() is None:
   try:monitor_send('STOP' if operator_stop else 'FINISH' if completed else 'ABORT')
   except (OSError,BrokenPipeError):pass
  try:logs['events'].append(dict(event='STOP_REQUESTED' if stopping else 'NEUTRAL_REQUESTED',time=fence,feedback_counts=stop_counts))
  except OSError as exc:error+='; cleanup event: '+repr(exc)
  while time.monotonic()<until:
   now=time.monotonic()
   if now-last>=.05 and not (stop_ok or neutral_ok):
    for a in [1,2,3]:
     for source in ([topics[a].client_id] if stopping else [topics[a].client_id]+([stream_source] if a==3 else [])):
      cleanup_sequence+=1
      msg=MotorRequest(client_id=source,request_id=(1<<62)+100+cleanup_sequence,valid_for=.3,kind=MotorRequest.OPERATION,operation=MotorRequest.DISABLE if stopping else MotorRequest.NEUTRAL);msg.header.stamp=n.get_clock().now().to_msg()
      try:topics[a].commands.publish(msg)
      except Exception as exc:error+='; output withdrawal: '+repr(exc)
    b=bilateral[0]
    controller_needed=controller_withdrawal_needed('stop' if stopping else 'neutral',
     b.phase if b else None,b.stop_confirmed if b else False,b.output_inhibited if b else False,
     b is not None and 0<=now-arrival['bilateral']<.2,last_control>0)
    if controller_needed and (stopping or bilateral_requested) and now-last_control>=.2 and operator.service_is_ready() and (pending_cleanup is None or pending_cleanup.done()):
     try:pending_cleanup=operator.call_async(request(BilateralControl.Request.STOP if stopping else BilateralControl.Request.NEUTRAL))
     except Exception as exc:error+='; controller withdrawal: '+repr(exc)
     last_control=now
    last=now
   rclpy.spin_once(n,timeout_sec=.001);monitor_poll(False)
   fresh=len(s)==3 and len(fb)==3 and bilateral[0] and arrival['bilateral']>fence and all(fence<s[a].feedback_receive_time<=now and fence<fb[a].receive_time<=now and fb[a].feedback_count>stop_counts.get(a,-1) and now-s[a].feedback_receive_time<.08 and now-fb[a].receive_time<.08 for a in [1,2,3])
   if fresh:
    stop_ok=stopping and controller_stopped(bilateral[0].phase,bilateral[0].stop_confirmed) and all(s[a].status==0 and s[a].phase in (0,4) and not s[a].active_source and not s[a].target_active and not s[a].task_active for a in [1,2,3])
    neutral_ok=not stopping and (bilateral[0].output_inhibited or bilateral[0].phase==BilateralState.IDLE) and all(not s[a].target_active and not s[a].task_active and (s[a].output_inhibited or s[a].status==0) for a in [1,2,3])
    if stop_ok:stop_elapsed=now-fence
   if (stop_ok or neutral_ok) and (monitor is None or monitor_result is not None):break
  if monitor is not None:
   try:monitor.wait(timeout=1.)
   except subprocess.TimeoutExpired:error+='; independent monitor has not exited'
   monitor_poll(False)
   if monitor_result is None or not monitor_result.get('stop_confirmed' if stopping else 'neutral_confirmed',False):error+='; independent output withdrawal unconfirmed'
   elif completed and not monitor_result.get('success',False):error+='; independent monitor failed: '+str(monitor_result.get('reason'))
   monitor.stdin.close();monitor.stdout.close();monitor_log.close();monitor=None
  try:
   if stop_ok:
    # Both senders have finished. Drain our last asynchronous control request,
    # then require a new stopped observation; a cached IDLE may precede that STOP.
    stop_ok=False
    if pending_cleanup is not None:
     wait(pending_cleanup.done,2.)
     reply=pending_cleanup.result()
     if not reply.success:raise RuntimeError('Final controller withdrawal rejected: '+reply.message)
    restore_fence=time.monotonic()
    wait(lambda:stopped_after_fence(s,fb,bilateral[0],arrival['bilateral'],restore_fence,time.monotonic()),2.)
    stop_ok=True;stop_elapsed=time.monotonic()-fence
    logs['events'].append(dict(event='CLEANUP_DRAINED',time=time.monotonic(),observation_fence=restore_fence,
     controller_request_pending=False,feedback_counts={a:fb[a].feedback_count for a in fb}))
   if changed:
    if not stop_ok:raise RuntimeError('Configuration restore pending explicit STOP; failed run remains enabled-neutral')
    set_trial_settings({name:config[name] for name in changed_names})
   if config and read_config()!=config:raise RuntimeError('Controller configuration restore readback differs')
   restored=True
  except BaseException as exc:error=error+'; restore: '+repr(exc)
  if recorder is not None:
   try:
    recorder.stdin.write(b'FINISH\n');recorder.stdin.flush();recorder.wait(timeout=3.)
    recorder_result=json.loads((args.output/'recorder-result.json').read_text())
    if recorder.returncode or not recorder_result['success']:raise RuntimeError('Recording failed')
   except BaseException as exc:error+='; recorder: '+repr(exc)
   recorder.stdin.close();recorder.stdout.close();recorder_log.close();recorder=None
  result=dict(driver_torque_amplitude=args.driver_torque_amplitude,research_pair_pulse_plan=pulse_plan,research_pair_pulse_records=pulse_records,startup_stationarity='position_window_research_raw_submit' if args.startup_position_window else 'velocity_dwell',protocol=args.protocol,protocol_version=g.get('protocol_version',1),driver_source=stream_source,controller_source=bilateral[0].controller_source if bilateral[0] is not None else None,driver_kp=args.driver_kp,driver_kd=args.driver_kd,driver_bandwidth=driver_bandwidth,recorder=recorder_result,success=not error and stop_ok and restored,error=error,stop_confirmed=stop_ok,configuration_restored=restored,condition=args.condition,requested_speed=args.speed,guards=dict(speed=args.speed_guard,torque=args.torque_guard,travel=args.travel_guard,temperature=None,feedback_age=.08),control_policy_version=2,ignored_legacy_guard_options=ignored,neutral_confirmed=neutral_ok,withdrawal='stop' if stopping else 'neutral',mechanical_deviation_max=mechanical_deviation,geometry=g,origins=origins,started=started,configuration=config,effective_configuration=effective,capabilities=caps,nominal_driver_refresh_hz=500,native_stream=stream_done,independent_guard=monitor_result,stop_request_time=fence if stopping else None,neutral_request_time=None if stopping else fence,stop_confirmation_seconds=stop_elapsed,script_sha256=script_sha256,registry_sha256=input_hashes.get('system_parameters_file',{}).get('sha256'),input_hashes=input_hashes,stream_binary_sha256=stream_binary_hash)
  if args.protocol in ('modal_probe','sliding_modal_probe'):result['modal_application_verification']='pending offline target/CAN audit; service acceptance alone is insufficient'
  if args.protocol=='sliding_modal_probe':result.update(direction=args.direction,driver_direction=args.direction,research_pulse_baseline=not pulse_plan,smoothness_qualification_allowed=not pulse_plan)
  result.update(requested_extra_viscous_a=args.extra_viscous_a,changed_parameter_names=changed_names,
   requested_common_velocity_high_frequency_ratio=args.common_velocity_high_frequency_ratio,
   requested_common_velocity_transition_time=args.common_velocity_transition_time,
   common_velocity_response=common_velocity_readback,
   native_launch_time=stream_launched,native_prestart_deadline=native_deadline(args.protocol,stream_launched) if stream_launched is not None else None,
   initial_controller_command_count=idle_command_count,enable_source=topics[3].client_id,
   final_observations=dict(states={str(a):convert(z) for a,z in s.items()},feedback={str(a):convert(z) for a,z in fb.items()},bilateral=convert(bilateral[0]) if bilateral[0] is not None else None))
  result.update(final_states=result['final_observations']['states'],final_feedback=result['final_observations']['feedback'],
   final_bilateral=result['final_observations']['bilateral'],stop_counts=stop_counts)
  for rows in logs.values():rows.close()
  with (args.output/'result.json').open('x') as out:out.write(json.dumps(result,indent=2,allow_nan=False)+'\n')
  for sig,handler in previous.items():signal.signal(sig,handler)
  n.destroy_node();rclpy.shutdown();print(json.dumps({k:v for k,v in result.items() if k!='capabilities'}),flush=True)
 if not result['success']:raise SystemExit(1)

if __name__=='__main__':main()
