"""Full normal runtime audit plus raw evidence for the pre-arm feedback gate."""
from pathlib import Path
import importlib.util,json,sys
base=Path(__file__).with_name('audit_coupled_native_runtime.py')
spec=importlib.util.spec_from_file_location('runtime_audit_base',base)
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def audit(d):
 r=m.audit(d)
 records=[json.loads(l)for l in(d/'coupled/records.jsonl').open()]
 requests=[x['value']for x in records if x['kind']=='recovery_request'and x['value'][3]==0]
 assert requests
 first_request=requests[0][2]
 source=[x['value']for x in records if x['kind']=='driver_tx'and x['value']['source']=='native_coupled430']
 ticks=sorted(set(x['accepted_steady']for x in source))
 arm_tick=max(t for t in ticks if t<=first_request)
 first_tick=min(ticks)
 assert arm_tick-first_tick<20000000 and arm_tick>first_tick
 early=[x for x in source if x['accepted_steady']<arm_tick]
 assert early and all(x['data']=='7fff7ff0001eb801'for x in early)
 continuity={}
 for axis in(1,3):
  samples=sorted({x['value']['ns']:x['value']for x in records if x['kind']=='raw_rx'and x['value']['axis']==axis and first_tick<x['value']['ns']<=arm_tick}.values(),key=lambda x:x['ns'])
  assert samples and all(x['status']==1 for x in samples)
  begin=0
  for j in range(1,len(samples)):
   if samples[j]['ns']-samples[j-1]['ns']>=4000000:begin=j
  tail=samples[begin:]
  span=tail[-1]['ns']-tail[0]['ns'];age=arm_tick-tail[-1]['ns']
  assert len(tail)>=4 and span>=6000000 and 0<=age<2000000
  continuity[str(axis)]=dict(samples=len(tail),span_ms=span/1e6,age_ms=age/1e6)
 r['startup_gate']=dict(passed=True,first_neutral_tick=first_tick,first_arm_request=first_request,arm_tick=arm_tick,neutral_before_arm_ms=(arm_tick-first_tick)/1e6,continuity=continuity,unchanged_handoff_deadline_ms=20)
 return r

if __name__=='__main__':
 r=audit(Path(sys.argv[1]));out=Path(sys.argv[2])
 with out.open('x')as f:json.dump(r,f,indent=2)
 print(json.dumps(r));sys.exit(0 if r['passed']else 2)
