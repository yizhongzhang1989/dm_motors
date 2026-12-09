"""Independent offline checks at actual model application events; no hardware admission."""
from pathlib import Path
import argparse,bisect,csv,hashlib,json,math
BIN=25/65535

def table(path):
 with path.open()as f:return [{k:float(v)for k,v in r.items()}for r in csv.DictReader(f)]

def interpolate(rows,key,at):
 times=[r['time']for r in rows]
 assert times[0]<=at<=times[-1]
 i=bisect.bisect_left(times,at)
 if times[i]==at:return rows[i][key]
 f=(at-times[i-1])/(times[i]-times[i-1])
 return rows[i-1][key]+f*(rows[i][key]-rows[i-1][key])

def audit(case):
 result=json.loads((case/'RESULT.json').read_text())
 trace=table(case/'trace.csv');samples=table(case/'samples.csv');commands=table(case/'commands.csv')
 assert all(math.isfinite(v)for rows in (trace,samples,commands)for row in rows for v in row.values())
 assert all(b['time']>a['time']for a,b in zip(trace,trace[1:]))
 for axis in (1,3):
  points=[r for r in samples if r['axis']==axis]
  assert all(b['acquired']>a['acquired']for a,b in zip(points,points[1:]))
 assert all(r['delivered']>=r['acquired']for r in samples)
 native={(int(r['axis']),round(r['acquired']*1e9)):r for r in samples}
 previous_ff=2047;reduction=neutral=None;previous_sequence=0;max_gap=0
 previous_application=None
 for c in commands:
  assert c['sequence']==previous_sequence+1
  previous_sequence=c['sequence']
  assert abs(c['applied']-c['decision']-.002)<1e-10
  if previous_application is not None:max_gap=max(max_gap,c['applied']-previous_application)
  previous_application=c['applied']
  kd,ff=int(c['kd']),int(c['ff']);assert 164<=kd<=491 and 0<=c['force']<=.65
  baseline=math.floor(2047.5+2.5*kd*5/4095+.5)
  assert ff==baseline-math.floor(c['force']*4095/20+.5)
  for axis,name in ((1,'a'),(3,'c')):
   acquired=c[name+'_acquired'];p=native[axis,round(acquired*1e9)]
   assert 0<=c['decision']-acquired<=.004 and p['delivered']<=c['decision']+1e-12
   assert abs(p['position']-c[name+'_position'])<1e-12
  if c['phase']in(3,4):
   assert kd==164
   if ff>previous_ff and reduction is None:reduction=c['applied']
   if ff==2048 and neutral is None:neutral=c['applied']
  previous_ff=ff
 events={}
 for label,at in [('first_reduction_raw',reduction),('first_neutral_raw',neutral)]:
  declared=result[label]
  assert(at is None and declared<0)or(at is not None and abs(at-declared)<1e-10)
  if at is None:
   events[label]=dict(passed=False,reason='No applied event');continue
  windows={}
  for window,needed,minimum in ((.02,BIN,5),(.1,4*BIN,31)):
   values={}
   for axis,name,sign in ((1,'a',1),(3,'c',-1)):
    points=[r for r in samples if r['axis']==axis and at-window-1e-12<=r['acquired']<=at+1e-12 and r['delivered']<=at+1e-12]
    supported=len(points)>=minimum and 0<=at-points[-1]['acquired']<=.004+1e-12 and all(b['acquired']-a['acquired']<=.004+1e-12 for a,b in zip(points,points[1:]))
    observed=sign*(points[-1]['position']-points[0]['position'])if points else 0
    truth=sign*(interpolate(trace,name+'_q',at)-interpolate(trace,name+'_q',at-window))
    values[name]=dict(samples=len(points),native_progress=observed,true_progress=truth,supported=supported,passed=supported and observed>=needed-1e-12 and truth>=needed)
   windows[str(window)]=values
  events[label]=dict(at=at,windows=windows,passed=all(v['passed']for w in windows.values()for v in w.values()))
 stop=result['C_STOP_time'];tail=[r for r in trace if r['time']>stop+5+1e-12]
 maximum_truth_spacing=max(b['time']-a['time']for a,b in zip(trace,trace[1:]))
 assert maximum_truth_spacing<=.002+1e-12
 assert stop>=0 and tail and tail[-1]['time']>=stop+10-maximum_truth_spacing-1e-12
 recovery={name:dict(last5s_position_range=max(r[name+'_q']for r in tail)-min(r[name+'_q']for r in tail),last5s_maximum_speed=max(abs(r[name+'_v'])for r in tail))for name in('a','c')}
 assert all(r['a_status']==r['c_status']==0 for r in tail)
 return dict(case=case.name,passed=result['physical_guard_passed']and not result['local_failed']and result['policy_phase']==5 and all(e['passed']for e in events.values()),
             events=events,commands=len(commands),maximum_application_gap=max_gap,recovery=recovery,
             local_failed=result['local_failed'],physical_guard_passed=result['physical_guard_passed'],
             recovery_capture_start=tail[0]['time'],recovery_capture_end=tail[-1]['time'],C_STOP_time=stop,
             hardware_admission=False,scope='Conditional model truth, actual native application events and causally delivered quantized feedback; not real hardware qualification.')

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('cases',nargs='+',type=Path);p.add_argument('--output',required=True,type=Path);args=p.parse_args()
 results=[audit(case)for case in args.cases]
 with args.output.open('x')as f:json.dump(dict(completed=True,cases=results,hardware_admission=False),f,indent=2);f.write('\n')
 print(json.dumps(dict(cases=len(results),passed=sum(r['passed']for r in results))))
