"""Independent check of finite broker recovery with C process stopped under load."""
from pathlib import Path
import csv,json,sys
def table(p):
 with p.open()as f:return list(csv.DictReader(f))
def audit(d):
 result=json.loads((d/'RESULT.json').read_text());p=d/'coupled'
 assert result['completed']and result['all_owned_exited']
 s=json.loads((p/'physics/SUMMARY.json').read_text())
 assert s['recording_closed']and s['runtime_completed']and s['physical_guard_passed']and s['pending']==0
 records=[json.loads(l)for l in(p/'records.jsonl').open()];g={}
 for row in records:g.setdefault(row['kind'],[]).append(row)
 pauses=[r for r in g['event']if r['value'].get('name')=='owned_signal'and r['value'].get('role')=='C'and r['value'].get('signal')==19]
 resumes=[r for r in g['event']if r['value'].get('name')=='owned_signal'and r['value'].get('role')=='C'and r['value'].get('signal')==18]
 assert len(pauses)==len(resumes)==1
 done=next(r for r in g['finite_recovery']if r['value'][3]==7)
 assert pauses[0]['row']<done['row']<resumes[0]['row']
 assert all(r['row']>done['row']for r in g.get('task_event',[]))
 assert all(r['value'][3]==0 for r in g['recovery_request'])
 fault=result['checks']['fault_decision'];assert fault[8]==2 and fault[9]>=.25
 status=done['value'];requested,brake,cstop,astop=status[4:8]
 assert 0<=brake-requested<8000000 and 300000000<=cstop-brake<310000000
 assert astop-cstop>=5000000000 and done['value'][2]-astop>=2100000000
 tx=[r['value']for r in g['tx_completed']];recovery=[v for v in tx if v['origin']==3]
 brakes=[v for v in recovery if v['frame']==dict(can_id=3,data='7fff7ff0000a4800')]
 assert brakes and brakes[0]['send_completed_steady']==brake
 assert all(b['send_completed_steady']-a['send_completed_steady']<4000000 for a,b in zip(brakes,brakes[1:]))
 assert cstop-brakes[-1]['send_completed_steady']<4000000
 assert not any(v['origin']==0 and v['frame']['can_id']in(1,3)and v['send_completed_steady']>requested for v in tx)
 for axis,stop in ((1,astop),(3,cstop)):
  assert any(v['frame']==dict(can_id=axis,data='fffffffffffffffd')and v['send_completed_steady']==stop for v in recovery)
  raw=[r['value']for r in g['raw_rx']if r['value']['axis']==axis and r['value']['ns']>stop and r['value']['status']==0]
  assert raw and raw[0]['ns']-stop<20000000
 assert all(r['value']['status']==0 for r in g['raw_rx']if r['value']['axis']==2)
 inputs=table(p/'physics/inputs.csv');applied=table(p/'physics/applied.csv')
 assert len(inputs)==len(applied)==s['inputs']==s['applied']
 indexed={int(v['sequence']):v for v in inputs};assert len(indexed)==len(inputs)
 for v in applied:
  u=indexed[int(v['sequence'])];assert (u['can_id'],u['data'])==(v['can_id'],v['data'])
  assert abs(float(v['device_time'])-int(u['due_step'])/s['integration_rate'])<1e-10
  if v['can_id']!='2047':
   delta=float(v['device_time'])-(int(u['received_host_ns'])-s['start_host_ns'])*1e-9
   assert .003-1e-12<=delta<=.003+1/s['integration_rate']+1e-12
 # Commands already in flight are retained and applied in the recorded model.
 after=(requested-s['start_host_ns'])*1e-9
 stops={axis:next(float(v['device_time'])for v in applied if int(v['can_id'])==axis and v['data']=='fffffffffffffffd'and float(v['device_time'])>after)for axis in(1,3)}
 truth=[{k:float(v)for k,v in x.items()}for x in table(p/'physics/state.csv')]
 tail=[v for v in truth if v['device_time']>stops[1]]
 assert tail and tail[-1]['device_time']-stops[1]>=5 and all(v['a_status']==v['c_status']==0 for v in tail)
 return dict(passed=True,driver_paused_until_broker_done=True,policy_fault_decision=fault,
  broker_C_brake_ms=(cstop-brake)/1e6,A_hold_ms=(astop-cstop)/1e6,
  post_A_off_observation_s=tail[-1]['device_time']-stops[1],model_maxima={k:s[k]for k in('max_travel','max_velocity','max_torque')},
  every_received_model_command_applied=True,scope='One conditional real-time coupled dynamics fault case,3ms modeled application; no actual hardware qualification.')
if __name__=='__main__':
 r=audit(Path(sys.argv[1]))
 with Path(sys.argv[2]).open('x')as f:json.dump(r,f,indent=2)
 print(json.dumps(r))
