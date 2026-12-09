"""One frozen current operating request with its declared retained route."""
from pathlib import Path
import argparse,json,sys,time,traceback
Q=Path(__file__).resolve().parent;sys.path[:0]=[str(Q),str(Q/'adapters'),str(Q.parent.parent)]
from workflow_common import read,ref,put,checked,module,STATUS,PACKAGES,REQUESTS
from sequence_budget import LIMITS,ROUTE_LIMITS,reserve,totals
from positioning_group import execute as position
from prepare_case import construct
from sequence_spec import load,match_state
SPEC=load(Q)
ROUTES=(tuple(SPEC['routes']),)
ROUTE_COUNTS=SPEC['route_counts']
TRIALS=(SPEC['request']['trial'],)

def selected(sequence_reference):
 s=read(sequence_reference);root=Path(sequence_reference['path']).parent
 pins={'sequence_driver':Q/'remaining_driver.py','case_driver':Q/'workflow_driver.py','positioning_driver':Q/'positioning_group.py','budget_owner':Q/'sequence_budget.py','sequence_requests':REQUESTS,'family_packages':PACKAGES,'execution_adapter':Q/'EXECUTION-ADAPTER-MANIFEST.json','work_metric':Q/'work_sequence_metrics.py','execution_package':Q/'EXECUTION-PACKAGE.json','work_design':Q/'REMAINING-WORKFLOW-DESIGN.json'}
 if any(s.get(k)!=ref(v) for k,v in pins.items()):raise ValueError('Exact frozen mixed-family workflow required')
 if (s.get('hardware_admission')is not True or s.get('software_fixture')is not False
     or s['resource_caps']!=LIMITS or s['route_caps']!=ROUTE_LIMITS or s['first_B_trial']!=SPEC['first_B_trial']
     or s['prospective_main_trials']!=list(TRIALS) or s['initial_physical_invocations']!=SPEC['initial_physical_invocations']
     or s['initial_candidate_attempts']!=SPEC['initial_candidate_attempts'] or s['maximum_AC_calls']!=0
     or any(s[k]!=SPEC[k] for k in ('phase_start','phase_deadline','preparation_deadline'))
     or s['automatic_retry']is not False or s.get('work_requirement_s')is not None
     or s['phase_deadline']!=s['phase_start']+5400 or s['preparation_deadline']!=s['phase_start']+3600):
  raise ValueError('Exact prepared request, counts, caps and original hardware clock required')
 package=read(s['execution_package'])
 if not package['passed']or not package['execution_ready']:raise ValueError('Qualified execution package required')
 for item in package['files']:checked(item)
 rows=read(REQUESTS)['requests'];design=read(s['work_design'])
 if rows!=[SPEC['request']] or len(rows)!=1 or [{k:r[k]for k in ('index','trial','family','settings')}for r in rows]!=design['cases']or design['routes']!=[list(x)for x in ROUTES]or design['route_counts']!=ROUTE_COUNTS:raise ValueError('Remaining acceptance cases differ')
 families=read(PACKAGES)['families'];plan=read(Q/'CANDIDATE-PLAN.json')
 if families['positive']['producer']!=plan['positive_source_binary']or families['negative']['producer']!=plan['source_binary']or any(f['controller']!=plan['controller']for f in families.values()):raise ValueError('Selected controller/source identity differs')
 state=read(STATUS);match_state(SPEC,state)
 if s.get('sequence_spec')!=ref(Q/'SEQUENCE-SPEC.json'):raise ValueError('Exact prepared sequence data required')
 if (state['active_phase']!=str(root)or not state['work_in_progress']or state['current_work_sequence_case']!=1
     or not state['normal_restoration_complete']or not state['all_axes_disabled']or not state['current_ordinary_core_restored']
     or state['physical_parent_invocations']!=SPEC['initial_physical_invocations'] or state['physical_motion_invocations']!=SPEC['initial_physical_invocations'] or state['candidate_physical_attempts']!=SPEC['initial_candidate_attempts']
     or any(state[k]!=s['initial_'+k.removeprefix('current_')]for k in ('current_binding','current_wrapper','current_environment','current_preparation'))
     or any((root/n).exists()for n in ('SEQUENCE-OWNER-INTENT.json','CLOSED.json','SEQUENCE-FAILURE.json','STOP'))
     or time.monotonic()>=s['preparation_deadline']):raise ValueError('Current state changed, stopped, attempted or expired')
 return s,root

def admit_negative(state):
 observer=module('mixed_negative_main_entry',checked(state['current_wrapper']))
 if observer.D!=read(state['current_binding']):raise ValueError('Current observer differs')
 fresh=observer.fresh()
 from negative_entry_guard import validate
 result=validate(fresh);native_sum=sum(fresh['snapshot'][port]['state']['native_position']for port in ('8081','8088'))
 if not 14.167260852979327<=native_sum<=14.184023804074162:raise ValueError('Original AC entry sum not restored')
 return dict(passed=True,current_binding=state['current_binding'],fresh=fresh,B_entry=result,AC_native_sum=native_sum,read_only=True)

def checkpoint(state,s,index,b_count,*,completed):
 expected=s['initial_physical_invocations']+b_count+completed
 if (state['physical_parent_invocations']!=expected or state['physical_motion_invocations']!=expected
     or state['candidate_physical_attempts']!=s['initial_candidate_attempts']+completed
     or state['current_work_sequence_case']!=index
     or not state['all_axes_disabled']or not state['normal_restoration_complete']or not state['current_ordinary_core_restored']
     or time.monotonic()>s['phase_deadline']):raise ValueError('Actual count, case, clock or disabled ordinary restoration differs')

def run(sequence_reference):
 s,root=selected(sequence_reference)
 intent=put(root/'SEQUENCE-OWNER-INTENT.json',dict(at=time.monotonic(),sequence=sequence_reference,source=ref(__file__),automatic_retry=False))
 completed=[];groups=[];metrics=[];first=s['first_B_trial'];b_count=0
 try:
  for index,request in enumerate(read(REQUESTS)['requests'],1):
   state=read(STATUS);checkpoint(state,s,index,b_count,completed=index-1)
   if (root/'STOP').exists()or time.monotonic()>=s['preparation_deadline']or time.monotonic()+600>=s['phase_deadline']:raise ValueError('Stopped or original preparation clock expired')
   prefix=None
   for route_number,route in enumerate(ROUTES[index-1],1):
    kwargs={}
    if route=='cross_near':
     if prefix is None:raise ValueError('Exact successful cross prefix required')
     kwargs=dict(prior_checkpoint=prefix['reviews'][-1],original_static=prefix['static_entry'],original_static_contract=prefix['static_reference_contract'])
    gr=position(sequence_reference,route,root/'positioning'/('before-%02d-%02d'%(index,route_number)),first,**kwargs)
    group=read(gr);count=len(group['reviews'])
    if not group['passed']or group['next_B_trial']!=first+count or count!=ROUTE_COUNTS[route]:raise ValueError('Positioning failed or changed declared route/count')
    first+=count;b_count+=count;groups.append(gr)
    if route=='cross_prefix':prefix=group
    if(root/'STOP').exists():raise ValueError('Stop requested after positioning')
    checkpoint(read(STATUS),s,index,b_count,completed=index-1)
   if(root/'STOP').exists():raise ValueError('Stop requested after positioning')
   state=read(STATUS);checkpoint(state,s,index,b_count,completed=index-1)
   if request['family']=='negative':put(root/('MAIN-%02d-ENTRY.json'%index),admit_negative(state))
   # Positive/held entry remains enforced by the original static/profile/live stages.
   case=root/('case%02d'%index);case.mkdir();reservation=reserve(sequence_reference,'AB',request['trial'])
   c=construct(sequence_reference,index,case,state);c['resource_reservation']=reservation
   cr=put(case/'EXECUTION-CONTRACT.json',c);put(case/'ENTRY-STATUS.json',state)
   sys.path.insert(0,c['selected_tooling']);from run_unloaded_lifecycle import observe
   command=['/usr/bin/python3','-B',s['case_driver']['path'],'--contract',cr['path'],'--sha256',cr['sha256']]
   result=observe(command,read(c['initial_environment']),case,'actual-case-driver',600.)
   put(case/'SEQUENCE-CASE-RUN.json',result)
   if result['returncode']:raise RuntimeError('Declared case failed; no retry or next case')
   closed=ref(case/'CASE-CLOSED.json');v=read(closed)
   if not v['passed']or not v['normal_restoration_complete']or not v['all_axes_disabled']:raise ValueError('Complete score, STOP and restoration required')
   metric=read(v['metrics']);state=read(STATUS);checkpoint(state,s,index+1,b_count,completed=index)
   resources=totals([read(p)for p in sorted((root/'resource-reservations').glob('*.json'))])
   expected=dict(physical=b_count+index,B=b_count,AB=index,AC=0,core=b_count+2*index,controller=index,paired32=2*(b_count+index),private=0,binary=0)
   if(resources['resources']!=expected or not metric['temperatures_passed']or metric['actual_source_start']<s['phase_start']or metric['actual_source_end']>s['phase_deadline']):raise ValueError('Actual resources, source clock or temperature differs')
   completed.append(closed);metrics.append(metric)
   put(root/('CASE-%02d-CHECKPOINT.json'%index),dict(passed=True,case=closed,resources=resources,completed_trials=list(TRIALS[:index]),next_case=index+1,next_B_trial=first,automatic_retry=False))
  return put(root/'REMAINING-RESULT.json',dict(passed=True,at=time.monotonic(),sequence=sequence_reference,intent=intent,completed_cases=completed,positioning_groups=groups,resources=resources,driven_work_enabled_s=sum(m['driven_work_enabled_s']for m in metrics),next_B_trial=first,moving_complete_cases=int(SPEC['request']['family']!='direct_held'),direct_held_cases=int(SPEC['request']['family']=='direct_held'),mandatory_cumulative_work_seconds=None,operator_handoff_pending=True,automatic_retry=False,goal_complete=False))
 except BaseException as error:
  failure=put(root/'REMAINING-OWNER-FAILURE.json',dict(at=time.monotonic(),error=repr(error),traceback=traceback.format_exc(),completed_cases=completed,completed_groups=groups,next_B_trial=first,automatic_retry=False,next_case_admitted=False,cleanup_owner='Selected original B or case owner'))
  if not(root/'SEQUENCE-FAILURE.json').exists():put(root/'SEQUENCE-FAILURE.json',dict(owner_failure=failure))
  raise

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--sequence',required=True);p.add_argument('--sha256',required=True);a=p.parse_args();print(json.dumps(run(dict(path=a.sequence,sha256=a.sha256))))
