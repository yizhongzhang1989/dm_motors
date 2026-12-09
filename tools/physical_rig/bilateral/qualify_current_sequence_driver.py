"""Real mixed conductor/case selection/accounting; physical child I/O is forbidden."""
from pathlib import Path
from unittest.mock import patch
import sys,json,time,copy,subprocess,ast
Q=Path(sys.argv[1]).resolve();sys.path[:0]=[str(Q),str(Q/'adapters')]
from workflow_common import read,ref,put,STATUS,PACKAGES,REQUESTS,selection
import remaining_driver as driver
import sequence_budget as budget
import workflow_driver as case_driver
families=read(PACKAGES)['families'];sys.path.insert(0,families['positive']['tooling']);import run_unloaded_lifecycle as lifecycle
SPEC=driver.SPEC
root=Q/'driver-fixtures';root.mkdir();before=ref(STATUS);original=read(STATUS);p=read(Q/'PLAN.json');results=[]
names=['AB-owner','AB-score','bad-count','hot','outside-clock','enabled-final','STOP-before-case']
if SPEC['routes']:names+=['B-first','B-endpoint','B-count']
if SPEC['request']['family']=='negative':names+=['main-entry']
faults=[(None,1)]+[((1,name),1)for name in names]
for ordinal,(fault,return_count)in enumerate(faults):
 d=root/('%03d'%ordinal);d.mkdir();sp=d/'STATUS.json';state=copy.deepcopy(original);state.update(physical_parent_invocations=SPEC['initial_physical_invocations'],physical_motion_invocations=SPEC['initial_physical_invocations'],candidate_physical_attempts=SPEC['initial_candidate_attempts'],next_AB_trial=SPEC['next_AB_trial'],next_B_trial=SPEC['first_B_trial'],active_phase=str(d),work_in_progress=True,current_work_sequence_case=1,normal_restoration_complete=True,all_axes_disabled=True,current_ordinary_core_restored=True);put(sp,state)
 now=time.monotonic();seq=dict(hardware_admission=True,software_fixture=False,budget_owner=ref(budget.__file__),resource_caps=budget.LIMITS,route_caps=budget.ROUTE_LIMITS,phase_start=now-1000,phase_deadline=now+4400,preparation_deadline=now+2600,first_B_trial=SPEC['first_B_trial'],initial_physical_invocations=SPEC['initial_physical_invocations'],initial_candidate_attempts=SPEC['initial_candidate_attempts'],case_driver=ref(Q/'workflow_driver.py'),sequence_requests=ref(REQUESTS),family_packages=ref(PACKAGES),work_metric=ref(Q/'work_sequence_metrics.py'),execution_adapter=ref(Q/'EXECUTION-ADAPTER-MANIFEST.json'))
 sr=put(d/'SEQUENCE.json',seq);calls=[];main=[];route_seen={};prefix_group=[None]
 def save(**changes):
  x=read(sp);x.update(changes);sp.write_text(json.dumps(x));return x
 def position(sequence,kind,directory,first,**kwargs):
  index=read(sp)['current_work_sequence_case'];ordinal=route_seen.get(index,0);assert kind==driver.ROUTES[index-1][ordinal];route_seen[index]=ordinal+1;directory.mkdir(parents=True);reviews=[]
  if kind=='cross_near':
   prior=prefix_group[0];assert kwargs==dict(prior_checkpoint=prior['reviews'][-1],original_static=prior['static_entry'],original_static_contract=prior['static_reference_contract'])
  else:assert not kwargs
  count=driver.ROUTE_COUNTS[kind]
  for offset in range(count):
   trial='B'+str(first+offset);calls.append(trial);budget.reserve(sequence,'B',trial,'cross_surface'if kind.startswith('cross_')else kind)
   x=read(sp);save(physical_parent_invocations=x['physical_parent_invocations']+1,physical_motion_invocations=x['physical_motion_invocations']+1)
   if fault==(index,'B-first'):raise RuntimeError('injected B failure')
   reviews.append(put(directory/(trial+'.json'),dict(passed=True,software_fixture=True)))
  group=dict(passed=fault!=(index,'B-endpoint'),next_B_trial=first+count+(fault==(index,'B-count')),reviews=reviews,static_entry=reviews[0],static_reference_contract=reviews[0])
  if kind=='cross_prefix':prefix_group[0]=group
  return put(directory/'GROUP-CLOSED.json',group)
 def entry(state):
  calls.append('negative-entry')
  if fault==(1,'main-entry'):raise ValueError('injected original main entry refusal')
  return dict(passed=True,software_fixture=True)
 def observe(command,environment,directory,label,seconds):
  assert label=='actual-case-driver';c,f,_=selection(ref(directory/'EXECUTION-CONTRACT.json'));index=c['case_index'];trial=driver.TRIALS[index-1];calls.append(trial);main.append(index)
  with patch.object(case_driver,'admission',return_value=(c,f,directory)):
   assert case_driver.selected(ref(directory/'EXECUTION-CONTRACT.json'))[0]==c
  assert c['active_trial']==trial and c['active_physical_invocation']==read(sp)['physical_parent_invocations']+1
  assert read(c['active_parameters'])==read(read(REQUESTS)['requests'][index-1]['parameters'])
  save(physical_parent_invocations=c['active_physical_invocation'],physical_motion_invocations=c['active_physical_invocation'],candidate_physical_attempts=SPEC['initial_candidate_attempts']+index,current_work_sequence_case=index+1)
  if fault==(index,'AB-owner'):return dict(returncode=1,software_fixture=True)
  m=dict(actual_source_start=seq['phase_start']+30*index,actual_source_end=seq['phase_start']+30*index+26,driven_work_enabled_s=25.5,temperatures_passed=fault!=(index,'hot'))
  if fault==(index,'outside-clock'):m['actual_source_start']=seq['phase_start']-1
  if fault==(index,'bad-count'):save(physical_parent_invocations=c['active_physical_invocation']+1)
  if fault==(index,'enabled-final'):save(all_axes_disabled=False)
  mr=put(directory/'METRIC.json',m);put(directory/'CASE-CLOSED.json',dict(passed=fault!=(index,'AB-score'),normal_restoration_complete=True,all_axes_disabled=True,metrics=mr))
  if fault==(index,'STOP-after-case'):(d/'STOP').write_text('software stop fixture\n')
  return dict(returncode=0,software_fixture=True)
 if fault==(1,'STOP-before-case'):(d/'STOP').write_text('offline stop before any operation\n')
 with patch.object(driver,'selected',return_value=(seq,d)),patch.object(driver,'STATUS',sp),patch.object(driver,'position',side_effect=position),patch.object(driver,'admit_negative',side_effect=entry),patch.object(lifecycle,'observe',side_effect=observe),patch.object(subprocess,'Popen',side_effect=AssertionError('Hardware process forbidden')):
  try:out=driver.run(sr)
  except (RuntimeError,ValueError)as e:
   assert fault is not None and(d/'SEQUENCE-FAILURE.json').exists()and not(d/'REMAINING-RESULT.json').exists();reason=str(e)
  else:
   assert fault is None;v=read(out);assert v['passed']and len(v['completed_cases'])==1 and v['moving_complete_cases']==int(SPEC['request']['family']!='direct_held') and v['direct_held_cases']==int(SPEC['request']['family']=='direct_held')
   assert v['driven_work_enabled_s']==25.5 and v['next_B_trial']==SPEC['first_B_trial']+SPEC['resource_caps']['B']
   assert v['resources']['resources']['physical']==SPEC['resource_caps']['physical'];reason='passed'
 if fault:
  i,name=fault
  assert all(n<=i for n in main)
  if name.startswith('B-')or name=='main-entry':assert i not in main
  before_attempts=len(list((d/'resource-reservations').glob('*.json')))
  try:budget.reserve(sr,'AB','AB999')
  except ValueError:pass
  else:raise AssertionError('Failed cohort admitted another operation')
  assert len(list((d/'resource-reservations').glob('*.json')))==before_attempts
 if fault!=(1,'STOP-before-case'):assert route_seen==({1:len(SPEC['routes'])}if SPEC['routes']else{})
 if fault is None:assert calls==['B'+str(SPEC['first_B_trial']+i)for i in range(SPEC['resource_caps']['B'])]+(['negative-entry']if SPEC['request']['family']=='negative'else[])+[SPEC['request']['trial']]
 if fault==(1,'STOP-before-case'):assert not main
 if fault is None:
  try:budget.reserve(sr,'B','B999','held_outward24')
  except ValueError:pass
  else:raise AssertionError('Forbidden B operation admitted')
 assert all(calls.count(v)==1 for v in set(calls))
 results.append(dict(fault=fault,return_count=return_count,passed=True,calls=calls,reason=reason))
assert ref(STATUS)==before
put(Q/'DRIVER-QUALIFICATION.json',dict(passed=True,source=ref(__file__),driver=ref(driver.__file__),budget=ref(budget.__file__),scenarios=results,real_case_construction_selection_and_budget=True,generic_data_driven_counts_and_routes=True,no_artificial_minimum_duration=True,hardware_IO_mocked=True,actual_status_unchanged=before,physical_calls=0,hardware_admission=False))
print(json.dumps(dict(passed=True,scenarios=len(results),hardware_calls=0)))
