#!/usr/bin/env python3
"""Isolated domain215 target-discovery tests; no CAN broker or hardware."""
import argparse, csv, hashlib, importlib.util, json, os, subprocess, time
from pathlib import Path

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--case',choices=('missing_recorder','shadow_complete','apply_complete','first_sequence2'));a=p.parse_args()
 assert os.environ.get('ROS_DOMAIN_ID')=='215','Only isolated domain215 is allowed'
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import QoSProfile,ReliabilityPolicy
 from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorSetpoint,MotorRequest,BilateralState
 from can_bus.msg import Status
 S=Path(__file__).parent;core=S.parent;plan=core/'base_plan.csv';config=core/'frozen_config.json';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
 spec=importlib.util.spec_from_file_location('supervisor_v2',S/'run_spatial_pilot.py');sup=importlib.util.module_from_spec(spec);spec.loader.exec_module(sup)
 a.output.mkdir(parents=True,exist_ok=False);rclpy.init();node=Node('spatial_mock_driver_v2')
 sp={i:node.create_publisher(MotorState,f'/motor_{i}/state',1) for i in (1,2,3)}
 fp={i:node.create_publisher(MotorFeedback,f'/motor_{i}/feedback',QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE)) for i in (1,2,3)}
 bus=node.create_publisher(Status,'/can/main/status',1);bil=node.create_publisher(BilateralState,'/bilateral_control/state',1)
 mutable={};counter={i:0 for i in (1,2,3)}
 def target(m):mutable.update(source=m.client_id,sequence=m.sequence)
 def control(m):
  mutable['controls'].append(m.operation)
  if m.operation==MotorRequest.NEUTRAL and m.client_id==mutable['source']:mutable['source']=''
 subscriptions=[node.create_subscription(MotorSetpoint,'/motor_2/target',target,1),node.create_subscription(MotorRequest,'/motor_2/control',control,1)]
 results=[]
 try:
  for name,mode,kind in [('missing_recorder','shadow','missing'),('shadow_complete','shadow','real'),('apply_complete','apply','real'),('first_sequence2','shadow','drop_first')]:
   if a.case and name!=a.case:continue
   out=a.output/name;out.mkdir();recout=out/'recorder';recout.mkdir();source='mockv2_'+name;recname='rig_recorder_'+source
   mutable.update(source='',sequence=0,controls=[]);enabled=False;started=None;producer_ready=False;arm_sent=False;control_ready=False;go_sent=False;abort_reason=None
   rec=None;recnode=None;recsub=None;recmessage=None;rec_messages=[];rec_lines=b'';fake_rows=[];rec_first=None
   identity=dict(schema=2,recorder_node=recname,created=time.monotonic(),source=source,epoch=51,backend='mock',port='no-hardware',can_bitrate=1000000,can_fd=False,mapping=dict(motor_id=2,master_id=18,mode=1,direction=1.,simulated=False,software_offset=0.,pmax=12.5,vmax=50.,tmax=10.),plan_sha256=sha(plan))
   ip=out/'identity.json';ip.write_text(json.dumps(identity))
   cmd=[str(a.binary),'--plan',str(plan),'--client',source,'--commands',str(out/'commands.jsonl'),'--summary',str(out/'summary.json'),'--ripple-config',str(config),'--ripple-config-sha',sha(config),'--session-identity',str(ip),'--session-identity-sha',sha(ip),'--mode',mode,'--recorder-node',recname,'--ready-timeout','1' if kind=='missing' else '10']
   err=(out/'producer.stderr').open('wb');proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err);os.set_blocking(proc.stdout.fileno(),False)
   begin=time.monotonic();lastfb=laststate=0.;last_rx=begin;buf=b'';messages=[];done=None;rec_error=None;expected_no_go=False
   def send(x):proc.stdin.write(x.encode());proc.stdin.flush()
   def mock_record(m):
    nonlocal recmessage,rec_first
    if m.sequence==1:return # deliberate recorder/application loss after matched discovery
    fake_rows.append(m.sequence)
    if rec_first is None:
     rec_first=m.sequence
     recmessage=dict(type='TARGETS_READY',source=source,recorder_node=recname,targets_flushed=True,target_qos_profile={'depth':4096,'reliability':1,'durability':2},first_sequences={'2':rec_first})
   try:
    while time.monotonic()-begin<30:
     now=time.monotonic();elapsed=now-started if started else 0.
     if kind!='missing' and rec is None and recnode is None and now-begin>.30:
      if kind=='real':
       rec_error=(out/'recorder.stderr').open('wb');rec=subprocess.Popen(['/usr/bin/python3',str(S/'record_only.py'),'--output',str(recout),'--duration','60','--node-name',recname,'--target-source',source,'--target-axes','2'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=rec_error);os.set_blocking(rec.stdout.fileno(),False)
      else:
       recnode=Node(recname);recsub=recnode.create_subscription(MotorSetpoint,'/motor_2/target',mock_record,QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE))
     if now-lastfb>=.0018:
      last_rx=now
      for axis in (1,2,3):
       counter[axis]+=1;q=-327.-.29*elapsed if axis==2 else 0.
       fp[axis].publish(MotorFeedback(motor_id=axis,feedback_count=counter[axis],receive_time=now,position=q,absolute_position=q,absolute_position_valid=True,velocity=-.29 if started and axis==2 else 0.,applied_target_sequence=mutable['sequence'] if axis==2 else 0))
      lastfb=now
     if now-laststate>=.01:
      for axis in (1,2,3):
       sp[axis].publish(MotorState(motor_id=axis,master_id=16+axis,mode=1,direction=1.,simulated=False,software_offset=0.,pmax=12.5,vmax=50.,tmax=10.,ready=True,feedback_fresh=True,absolute_position_valid=True,feedback_receive_time=last_rx,phase=2 if enabled and axis==2 else 0,status=1 if enabled and axis==2 else 0,active_source=mutable['source'] if axis==2 else '',output_inhibited=not bool(mutable['source']) if axis==2 else True,applied_target_sequence=mutable['sequence'] if axis==2 else 0))
      bus.publish(Status(epoch=51,backend='mock',port='no-hardware',can_bitrate=1000000,can_fd=False,ready=True,endpoint_ready=True));bil.publish(BilateralState());laststate=now
     rclpy.spin_once(node,timeout_sec=.0001)
     if recnode:rclpy.spin_once(recnode,timeout_sec=0)
     if rec:
      try:rec_lines+=os.read(rec.stdout.fileno(),65536)
      except BlockingIOError:pass
      while b'\n' in rec_lines:
       line,rec_lines=rec_lines.split(b'\n',1);m=json.loads(line);rec_messages.append(m)
       if m['type']=='TARGETS_READY':recmessage=m
     try:buf+=os.read(proc.stdout.fileno(),65536)
     except BlockingIOError:pass
     while b'\n' in buf:
      line,buf=buf.split(b'\n',1);m=json.loads(line);messages.append(m)
      if m['type']=='READY':producer_ready=True;enabled=True
      if m['type']=='ENABLED_READY' and not arm_sent:send('ARM\n');arm_sent=True
      if m['type']=='CONTROL_READY':control_ready=True
      if m['type']=='START':started=m['started']
      if m['type']=='DONE':done=m
     if control_ready and not go_sent and abort_reason is None:
      try:
       if sup.recorder_target_readiness(recmessage,source,recname):send('GO\n');go_sent=True
      except RuntimeError as error:abort_reason=str(error);expected_no_go=True;send('ABORT\n')
     if done is not None and proc.poll() is not None:break
     if proc.poll() is not None and not done:break
    if proc.poll() is None:send('ABORT\n');proc.wait(timeout=3)
    assert done is not None,(name,'noDONE',(out/'producer.stderr').read_text())
    summary=json.loads((out/'summary.json').read_text());logs=[json.loads(x) for x in (out/'commands.jsonl').read_text().splitlines()];targets=[x for x in logs if x.get('message_type')=='MotorSetpoint'];discovery=[x for x in logs if x.get('event')=='recorder_discovery']
    assert any(not x['ready'] for x in discovery),'delayed/missing endpoint was not exercised'
    if kind=='missing':assert not producer_ready and not arm_sent and not targets and summary['reason']=='discovery_timeout'
    elif kind=='drop_first':assert expected_no_go and not go_sent and started is None and targets and all(x['phase']=='arming' for x in targets) and rec_first==2
    else:
     assert summary['success'] and summary['actual_duration']>=15.1,(name,summary)
     assert recmessage['first_sequences']=={'2':1} and recmessage['targets_flushed'] is True
     rec.stdin.write(b'FINISH\n');rec.stdin.flush()
     until=time.monotonic()+3
     while rec.poll() is None and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.001)
     assert rec.poll()==0,(name,'recorder exit',rec.poll())
     rt=[json.loads(x) for x in (recout/'targets.jsonl').read_text().splitlines()];rt=[x for x in rt if x['client_id']==source]
     seq=[x['sequence'] for x in rt];assert seq==list(range(1,summary['axes']['2']['last_sequence']+1)),(name,len(seq),seq[:4],seq[-4:])
     expected={x['sequence']:x for x in targets}
     for x in rt:
      assert all(x['target'][k]==expected[x['sequence']][k] for k in ('position','velocity','kp','kd','torque'))
     assert all(x['applied_code']==(x['candidate_code'] if mode=='apply' else 0) for x in targets if x['phase']=='plan')
     arm=next(x for x in discovery if x['stage']=='before_arm');ready=next(x for x in discovery if x['stage']=='before_ready' and x['ready']);assert arm['ready'] and arm['recorder_gid']==ready['recorder_gid'] and arm['time']<targets[0]['monotonic_before']
    result=dict(name=name,mode=mode,kind=kind,passed=True,reason=summary['reason'],go_sent=go_sent,first_recorded_sequence=recmessage.get('first_sequences') if recmessage else None,recorded_targets=len(rt) if kind=='real' else len(fake_rows),target_commands=len(targets),max_gap=summary['max_gap'],abort_reason=abort_reason)
    results.append(result);(out/'messages.json').write_text(json.dumps(dict(producer=messages,recorder=rec_messages),indent=2));print(json.dumps(result),flush=True)
   finally:
    if proc.poll() is None:proc.terminate();proc.wait(timeout=3)
    if rec and rec.poll() is None:rec.terminate();rec.wait(timeout=3)
    if recnode:recnode.destroy_node()
    err.close()
    if rec_error:rec_error.close()
  (a.output/'RESULTS.json').write_text(json.dumps(dict(domain=215,hardware_used=False,cases=results),indent=2)+'\n')
 finally:
  node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
