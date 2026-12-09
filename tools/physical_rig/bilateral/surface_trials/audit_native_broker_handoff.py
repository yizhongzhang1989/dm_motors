"""Independent raw audit of combined native driver/broker private handoff."""
from pathlib import Path
import hashlib,json,sys
FD='fffffffffffffffd';A='7fff7ff000333802';C='7fff7ff0000a4800'
def audit(d):
 r=json.loads((d/'RESULT.json').read_text());assert r['completed'] and r['all_owned_exited'] and not r['hardware_admission']
 records=d/r['case']/'records.jsonl';groups={};rows=[]
 for line in records.open():
  x=json.loads(line);rows.append(x);groups.setdefault(x['kind'],[]).append(x['value'])
 tx=groups['tx_completed'];rx=groups['raw_rx'];states=groups['finite_recovery'];events=groups['event']
 for c in r['cleanup']:assert c['exited'] and c['process_absent'] and not Path('/proc',str(c['pid'])).exists()
 assert all(b['dispatch_id']>a['dispatch_id'] for a,b in zip(tx,tx[1:]))
 armed=next(v for v in states if v[3]==1)
 final=next(v for v in states if v[3]in(7,8))
 recovery=[v for v in tx if v['origin']==3]
 shutdown=[v for v in tx if v['origin']==2 and v['send_completed_steady']>=armed[2]]
 assert len(shutdown)==12 and all(v['frame']['data']==FD for v in shutdown)
 first_stop=min(v['send_completed_steady']for v in shutdown)
 assert not any(v['send_completed_steady']>first_stop for v in recovery)
 allowed={(1,A),(3,C),(1,FD),(3,FD)}|{(2047,f'{a:02x}00cc0000000000')for a in (1,2,3)}
 for v in recovery:
  assert (v['frame']['can_id'],v['frame']['data'])in allowed
  assert v['selected_steady']<=v['send_started_steady']<=v['send_completed_steady']
  assert v['active']==(v['frame']['data']in(A,C))
 out=dict(case=r['case'],passed=True,terminal_phase=final[3],recovery_frames=len(recovery),shutdown_frames=12)
 if final[3]==7:
  requested,brake,cstop,astop=final[4:8]
  assert 5000000000<=astop-cstop<5010000000
  normal=r['case']=='normal_handoff'
  cframes=[v for v in recovery if v['frame']['can_id']==3 and v['frame']['data']==C]
  if normal:
   assert not cframes and brake<requested<=cstop and cstop-requested<8000000
   witness=[v for v in tx if v['frame']['can_id']==3 and brake<=v['send_completed_steady']<=requested]
   assert witness and witness[0]['send_completed_steady']==brake
   assert all(v['origin']==0 and v['frame']['data']==C for v in witness)
   assert all(b['send_completed_steady']-a['send_completed_steady']<4000000 for a,b in zip(witness,witness[1:]))
   assert witness[-1]['send_completed_steady']-brake>=300000000 and requested-witness[-1]['send_completed_steady']<4000000
   assert any(v['name']=='early_normal_request_rejected' for v in events)
   out.update(ordinary_brake_witness_frames=len(witness),normal_request_to_C_stop_us=(cstop-requested)/1e3,no_second_C_brake=True)
  else:
   assert cframes and cframes[0]['send_completed_steady']==brake and requested<=brake
   assert 300000000<=cstop-brake<310000000
   assert not any(v['origin']==0 and v['frame']['can_id']==3 and v['frame']['data']==FD and v['send_completed_steady']>=requested for v in tx)
  segment=[v for v in tx if recovery[0]['dispatch_id']<=v['dispatch_id']<=shutdown[0]['dispatch_id']]
  assert all(v['origin']==3 for v in segment[:-1])
  assert all(b['dispatch_id']==a['dispatch_id']+1 for a,b in zip(segment,segment[1:]))
  for axis,stop in ((1,astop),(3,cstop)):
   assert any(v['frame']['can_id']==axis and v['frame']['data']==FD and v['send_completed_steady']==stop for v in recovery)
   enabled=[v for v in rx if v['axis']==axis and brake<=v['ns']<stop]
   assert enabled and all(v['status']==1 for v in enabled)
  tail=[]
  for axis in (1,2,3):
   pts=[v for v in rx if v['axis']==axis and astop<v['ns']<=final[2]]
   assert pts;pts=pts[next(i for i,v in enumerate(pts)if v['status']==0):]
   assert all(v['status']==0 for v in pts)
   assert all(b['ns']-a['ns']<20000000 for a,b in zip(pts,pts[1:]))
   assert 0<=final[2]-pts[-1]['ns']<20000000;tail.append(pts[0]['ns'])
  joint=(final[2]-max(tail))/1e9;assert joint>=2.1
  assert all(v['status']==0 for v in rx if v['axis']==2 and armed[2]<=v['ns']<=final[2])
  out.update(c_brake_ms=(cstop-brake)/1e6,a_hold_ms=(astop-cstop)/1e6,joint_disabled_span_s=joint)
  if r['case']=='C_paused':
   signals=[v for v in events if v['name']=='owned_signal' and v['role']=='C']
   assert any(v['signal']==19 for v in signals)
   # SIGCONT occurs during owned teardown, after broker completion observation.
   assert r['checks']['phase']==7
   done_row=next(v['row']for v in rows if v['kind']=='finite_recovery'and v['value'][3]==7)
   c_signals=[v for v in rows if v['kind']=='event'and v['value']['name']=='owned_signal'and v['value']['role']=='C']
   pause=next(v['row']for v in c_signals if v['value']['signal']==19)
   resume=next(v['row']for v in c_signals if v['value']['signal']==18)
   assert pause<done_row<resume
   assert all(v['row']>resume for v in rows if v['kind']=='task_event')
   out['C_resume_and_task_event_after_broker_done']=True
  if r['case']=='local_duplicate':
   reqs=groups['recovery_request'];assert any(v[3]==0 for v in reqs)and any(v[3]==1 for v in reqs)
   task=groups['task_event'][-1]
   assert task['state']==3 and not task['result']['success']
   done_row=next(v['row']for v in rows if v['kind']=='finite_recovery'and v['value'][3]==7)
   assert all(v['row']>done_row for v in rows if v['kind']=='task_event')
   out['task_result_after_full_broker_observation']=True
   assert task['result']['message']=='Native feedback time/value invalid; broker recovery complete'
   assert next(v for v in states if v[3]==1)[2] < int(groups['adaptive_decision'][0][1]*1e9)
 else:
  for axis in (1,2,3):
   stop=min(v['send_completed_steady']for v in shutdown if v['frame']['can_id']==axis)
   assert any(v['axis']==axis and v['status']==0 and v['ns']>stop for v in rx)
  assert r['case']in('explicit_stop','raw_motion_limit')
  if r['case']=='explicit_stop':assert not recovery
 out['records']=dict(path=str(records),sha256=hashlib.sha256(records.read_bytes()).hexdigest())
 return out
if __name__=='__main__':
 D=Path(sys.argv[1]);out=Path(sys.argv[2]);cases=[audit(p)for p in sorted(D.glob('private00*'))if p.is_dir()]
 assert len(cases)==5
 with out.open('x')as f:json.dump(dict(completed=True,cases=cases,scope='Combined private protocol behavior. No full normal moving-release or hardware admission.'),f,indent=2)
 print(json.dumps(cases))
