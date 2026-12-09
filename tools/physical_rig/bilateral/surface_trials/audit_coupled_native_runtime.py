"""Join actual private process control, modeled device application and physical motion."""
from pathlib import Path
import bisect,csv,json,math,sys,hashlib
BIN=25/65535

def table(path):
 with path.open()as f:return list(csv.DictReader(f))
def decoded(code):
 b=bytes.fromhex(code);return -12.5+((b[1]<<8)|b[2])*25/65535,-50+((b[3]<<4)|(b[4]>>4))*100/4095,-10+(((b[4]&15)<<8)|b[5])*20/4095

def audit(D):
 R=json.loads((D/'RESULT.json').read_text());assert R['completed']and R['all_owned_exited'];P=D/'coupled';S=json.loads((P/'physics/SUMMARY.json').read_text())
 assert S['runtime_completed']and S['physical_guard_passed']and S['pending']==0
 records=[json.loads(l)for l in(P/'records.jsonl').open()];g={}
 for r in records:g.setdefault(r['kind'],[]).append(r['value'])
 decisions=g['adaptive_decision'];assert [int(x[0])for x in decisions]==list(range(len(decisions)))
 assert list(dict.fromkeys(int(x[8])for x in decisions))==list(range(6))
 assert all(0<=x[1]-x[2]<=.004 and 0<=x[1]-x[5]<=.004 for x in decisions)
 assert all(0<=x[9]<=.65 and 164<=x[10]<=491 for x in decisions)
 for x in decisions:
  assert int(x[11])==math.floor(2047.5+2.5*x[10]*5/4095+.5)-math.floor(x[9]*4095/20+.5)
 raw=g['raw_rx'];by_axis={a:sorted([v for v in raw if v['axis']==a],key=lambda v:v['ns'])for a in(1,3)}
 first_withdraw=next(x for x in decisions if x[8]==3)
 entry=next(x for x in decisions if x[8]==2);assert (int(entry[0])-25)%5>=2
 witness={}
 for axis,index,sign in ((1,2,1),(3,5,-1)):
  end=first_withdraw[index];pts=[v for v in by_axis[axis]if v['ns']*1e-9<=end+1e-9]
  last=next(v for v in reversed(pts)if abs(v['ns']*1e-9-end)<1e-9)
  assert abs(decoded(last['data'])[0]-first_withdraw[index+1])<1e-12
  for window,need,count in ((.02,2*BIN,5),(.1,5*BIN,31)):
   used=[v for v in pts if end-window-1e-9<=v['ns']*1e-9<=end+1e-9]
   progress=sign*(decoded(used[-1]['data'])[0]-decoded(used[0]['data'])[0])
   assert len(used)>=count and progress>=need-1e-12 and used[0]['ns']*1e-9-(end-window)<=.004
   witness[f'{axis}:{window}']=dict(samples=len(used),native_progress=progress)
 inputs=table(P/'physics/inputs.csv');applied=table(P/'physics/applied.csv');assert len(inputs)==len(applied)==S['inputs']==S['applied']
 indexed={int(v['sequence']):v for v in inputs};rate=S['integration_rate'];t0=S['start_host_ns']
 assert len(indexed)==len(inputs)
 for v in applied:
  u=indexed[int(v['sequence'])];assert(u['can_id'],u['data'])==(v['can_id'],v['data'])
  assert abs(float(v['device_time'])-int(u['due_step'])/rate)<1e-10
  if u['can_id']!='2047':
   delay=float(v['device_time'])-(int(u['received_host_ns'])-t0)*1e-9
   assert .003-1e-12<=delay<=.003+1/rate+1e-12
 # Match source decisions to ordinary outgoing driver frames by their preserved
 # acceptance clock, then to the broker and modeled application, in time order.
 source=[v for v in g['driver_tx']if v['source']=='native_coupled430'];assert source
 assert all(b['source_sequence']>=a['source_sequence']for a,b in zip(source,source[1:]))
 for a,b in zip(source,source[1:]):
  if a['source_sequence']==b['source_sequence']:assert(a['data'],a['accepted_steady'])==(b['data'],b['accepted_steady'])
 unique=sorted(set(v['source_sequence']for v in source));assert unique==list(range(1,unique[-1]+1))
 model_c=[v for v in applied if v['can_id']=='3'];events={}
 previous_ff=None
 for x in decisions:
  if x[8]not in(3,4):continue
  ff=int(x[11]);name=None
  if x[8]==3 and previous_ff is not None and ff>previous_ff and 'reduction'not in events:name='reduction'
  if ff==2048 and 'neutral'not in events:name='neutral'
  previous_ff=ff
  if name is None:continue
  v=next(v for v in source if abs(v['accepted_steady']*1e-9-x[1])<1e-9)
  c=next(c for c in model_c if c['data']==v['data']and int(indexed[int(c['sequence'])]['received_host_ns'])>=v['sent_steady'])
  events[name]=dict(decision=x[1],application=float(c['device_time']),code=c['data'])
 assert set(events)=={'reduction','neutral'}
 trace=[{k:float(v)for k,v in x.items()}for x in table(P/'physics/state.csv')]
 # The destructor records a final point; it may coincide with a500Hz point.
 trace=[v for i,v in enumerate(trace)if i==0 or v['device_time']>trace[i-1]['device_time']]
 times=[v['device_time']for v in trace]
 def interp(key,t):
  j=bisect.bisect_left(times,t);assert 0<j<len(times)
  if times[j]==t:return trace[j][key]
  a,b=trace[j-1],trace[j];f=(t-a['device_time'])/(b['device_time']-a['device_time']);return a[key]+f*(b[key]-a[key])
 for event in events.values():
  at=event['application'];event['moving']={}
  for axis,key,sign in ((1,'a_q',1),(3,'c_q',-1)):
   for window,need,count in ((.02,BIN,5),(.1,4*BIN,31)):
    pts=[v for v in by_axis[axis]if at-window<=(v['ns']-t0)*1e-9<=at]
    progress=sign*(decoded(pts[-1]['data'])[0]-decoded(pts[0]['data'])[0])
    truth=sign*(interp(key,at)-interp(key,at-window))
    supported=len(pts)>=count and at-(pts[-1]['ns']-t0)*1e-9<=.004 and all(b['ns']-a['ns']<=4000000 for a,b in zip(pts,pts[1:]))
    event['moving'][f'{axis}:{window}']=dict(native_progress=progress,true_progress=truth,samples=len(pts),passed=supported and progress>=need-1e-12 and truth>=need)
 stops={a:next(float(v['device_time'])for v in applied if int(v['can_id'])==a and v['data']=='fffffffffffffffd'and float(v['device_time'])>events['neutral']['application'])for a in(1,3)}
 tail=[v for v in trace if v['device_time']>stops[1]];assert tail and tail[-1]['device_time']-stops[1]>=5
 assert all(v['a_status']==v['c_status']==0 for v in tail)
 done=next(v for v in g['finite_recovery']if v[3]==7);done_row=next(v['row']for v in records if v['kind']=='finite_recovery'and v['value'][3]==7)
 assert all(v['row']>done_row for v in records if v['kind']=='task_event')
 assert g['task_event'][-1]['state']==2 and g['task_event'][-1]['result']['success']
 recovery=[v for v in g['tx_completed']if v['origin']==3];assert recovery
 assert not any(v['frame']['can_id']==3 and v['frame']['data']!='fffffffffffffffd'for v in recovery)
 assert done[7]-done[6]>=5000000000
 # Independently witness the ordinary fixed C brake preceding normal handoff.
 witness_frames=[v for v in g['tx_completed']if v['frame']['can_id']==3 and done[5]<=v['send_completed_steady']<=done[4]]
 assert witness_frames and all(v['origin']==0 and v['frame']['data']=='7fff7ff0000a4800'for v in witness_frames)
 assert witness_frames[-1]['send_completed_steady']-witness_frames[0]['send_completed_steady']>=300000000
 assert all(b['send_completed_steady']-a['send_completed_steady']<4000000 for a,b in zip(witness_frames,witness_frames[1:]))
 return dict(passed=all(v['passed']for e in events.values()for v in e['moving'].values()),physical_guard_passed=True,
  commands_and_replies_from_integrated_dynamics=True,decisions=len(decisions),native_start_witness=witness,events=events,
  modeled_C_stop=stops[3],modeled_A_stop=stops[1],post_A_off_observation_s=tail[-1]['device_time']-stops[1],
  maximum_native_age_ms=max(max(v[1]-v[2],v[1]-v[5])for v in decisions)*1000,
  no_duplicate_broker_brake=True,task_success_after_broker_done=True,model_maxima={k:S[k]for k in('max_travel','max_velocity','max_torque')},
  scope='One conditional coupled private runtime. Sampled truth interpolation spacing2ms; no real hardware qualification.')
if __name__=='__main__':
 r=audit(Path(sys.argv[1]));out=Path(sys.argv[2])
 with out.open('x')as f:json.dump(r,f,indent=2)
 print(json.dumps(r));sys.exit(0 if r['passed']else 2)
