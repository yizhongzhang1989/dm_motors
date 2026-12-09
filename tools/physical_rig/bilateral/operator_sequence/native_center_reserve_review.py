"""Check accepted default-mode commands and actual native-wire domain exposure."""
from pathlib import Path
import csv,json,math,re,sys,time
Q=Path(__file__).resolve().parent
sys.path.insert(0,str(Q/'adapters'))
from workflow_common import ref,read,put,checked
CONSUMER_REFERENCE=read(Q/'REMAINING-FAMILIES-v2.json')['families']['positive']['controller_replay']

def performance_scope(performance):
 if performance['family']=='direct_held':
  result=performance['scoring_result']
  if not result['passed'] or not all(result['checks'].values()) or len(result['release_scores'])!=4:
   raise ValueError('Original strict held and four release scores required')
  if performance.get('acceptance_scope')=='strict_stationary_loaded_contact_with_composed_functional_release_v1':
   functional=result['functional_release']
   if not functional['eligible'] or not functional['functional_release_passed']:raise ValueError('Composed functional release required')
   return dict(full_functional_cycle_qualified=False,direct_held_release_qualified=True,
       fine_precision_passed=True,precision_scope='Original fine precision retained; composed relative recovery interval',
       original_four_release_scores_passed=functional['original_four_release_scores_passed'],
       functional_definition_policy=result['functional_definition_policy'])
  return dict(full_functional_cycle_qualified=False,direct_held_release_qualified=True,
      fine_precision_passed=True,precision_scope='Original four direct-held release recovery scores')
 return dict(full_functional_cycle_qualified=True,direct_held_release_qualified=False,
     fine_precision_passed=read(performance['functional_release'])['fine_output_precision_passed'],
     precision_scope='Separate moving-release fine-output observation')

def encoded(t):
 c=[int((t[k]-lo)/(hi-lo)*maximum)for k,lo,hi,maximum in [('position',-12.5,12.5,65535),('velocity',-50,50,4095),('kp',0,500,4095),('kd',0,5,4095),('torque',-10,10,4095)]]
 p,v,kp,kd,f=c
 return bytes([p>>8,p&255,v>>4,((v&15)<<4)|(kp>>8),kp&255,kd>>4,((kd&15)<<4)|(f>>8),f&255]).hex()

def command_native(t):
 wire=encoded(t);b=bytes.fromhex(wire)
 kp=((b[3]&15)<<8)|b[4];d=((b[5]<<4)|(b[6]>>4))*5/4095
 v=((b[2]<<4)|(b[3]>>4))*100/4095-50;ff=(((b[6]&15)<<8)|b[7])*20/4095-10
 if kp!=0:raise ValueError('Original native P0 required')
 center=d*v+ff
 return dict(wire=wire,D=d,velocity_reference=v,FF=ff,center=center,bound=abs(center)+.5*d)

def inspect_rows(rows,observations):
 count=0;full=0;maximum={'A':0.,'B':0.};maximum_envelope={'A':0.,'B':0.};changes=0
 if len(rows)!=len(observations):raise ValueError('Complete actual observation coverage required')
 for row,obs in zip(rows,observations):
  w=float(row['contact_weight'])
  if not 0<=w<=1 or int(row['index'])!=int(obs[0]):raise ValueError('Finite weight and exact row required')
  for axis,offset,limit in [('A',9,.8),('B',19,.64+.16*w)]:
   t=dict(position=float(row['candidate_'+axis+'_p']),velocity=float(row['candidate_'+axis+'_v']),kp=float(row['candidate_'+axis+'_kp']),kd=float(row['candidate_'+axis+'_kd']),torque=float(row['new_ff_'+axis]))
   d=command_native(t);velocity=obs[offset+2];effort=d['D']*(d['velocity_reference']-velocity)+d['FF']
   if not math.isfinite(velocity)or abs(velocity)>.5 or not math.isfinite(effort)or abs(effort)>limit:raise ValueError('Original actual-sample force/speed budget exceeded')
   for key in ['D','center','bound']:
    if abs(d[key]-float(row['headroom_'+axis+'_'+key]))>1e-10:raise ValueError('Final codec diagnostic mismatch')
   if abs(effort-float(row['new_native_'+axis]))>1e-10 or d['D']!=float(row['reserve_'+axis+'_original_D']):raise ValueError('Native D or actual estimate changed')
   delta=int(row['reserve_'+axis+'_code_change']);old=float(row['reserve_'+axis+'_oldcenter']);new=float(row['reserve_'+axis+'_center']);changed=int(row['reserve_'+axis+'_changed'])
   if abs(delta)>1 or changed!=(delta!=0)or abs(new)>abs(old)or old*new<0 or abs(new-old-delta*20/4095)>1e-12:raise ValueError('One-code center reserve invariant failed')
   if w==0 and changed:raise ValueError('Fully free reserve must be exact no-op')
   if w>0 and abs(new-d['center'])>1e-10:raise ValueError('Changed contact command differs from reserve result')
   maximum[axis]=max(maximum[axis],abs(effort));maximum_envelope[axis]=max(maximum_envelope[axis],d['bound']);changes+=changed
  count+=1
  if w==1 and int(row['reserve_B_changed']):full+=1
 if count==0:raise ValueError('No actual commands')
 return dict(pairs=count,full_weight_changed_B_pairs=full,changed_axes=changes,maximum_actual_sample_estimate=maximum,maximum_reported_full_velocity_envelope=maximum_envelope,global_envelope_is_not_admission=True)


def precommand_neutral_state(v, first_dispatch):
 """Only a witnessed neutral state before the first computed pair is exempt."""
 if v['command_count'] != 0:return False
 if not (v['host_time'] < first_dispatch and v['source_time']+v['source_time_uncertainty'] < first_dispatch):
  raise ValueError('Zero command count after first computed pair')
 if any(v[k] != 0 for k in ['gain_scale','decoded_kp','decoded_kd','estimated_torque_a','estimated_torque_b','raw_torque_a','raw_torque_b']):
  raise ValueError('Pre-command state is not neutral')
 for name in ['target_a','target_b']:
  t=v[name]
  if t['mode']!=1 or any(t[k]!=0 for k in ['position','velocity','kp','kd','torque','velocity_limit','current_ratio']):
   raise ValueError('Pre-command target is not neutral')
 return True


def evaluate(trial):
 trial=Path(trial);performance=read(trial/'WORK-SEQUENCE-PERFORMANCE.json')
 if not performance['passed']or not performance['normal_restoration_complete']:raise ValueError('Restored successful cycle required')
 actual=read(trial/'replay/ACTUAL-CONTROLLER-REVIEW.json');consumer=read(CONSUMER_REFERENCE);run=read(trial/'replay/RUN.json');args=run['command']
 if actual['reused_from']!=CONSUMER_REFERENCE or not actual['passed']or actual['result']['maximum_request_error']!=0:raise ValueError('Exact candidate actual-command replay required')
 if run['returncode']!=0 or len(args)!=9 or args[0]!=consumer['binary']['path']or any(x.startswith('--')for x in args[1:]):raise ValueError('Default exact actual-command mode required')
 checked(consumer['binary']);rows=list(csv.DictReader((trial/'replay/replay.csv').open()));observations=[list(map(float,l.split()))for l in(trial/'replay/observations.txt').read_text().splitlines()[1:]];review=inspect_rows(rows,observations)
 if review['pairs']!=actual['result']['baseline_pairs']:raise ValueError('Incomplete actual-command coverage')
 result=read(trial/'capture/result.json');cid=result['controller_source'];targets={(x['axis'],x['sequence']):x['target']for x in map(json.loads,(trial/'capture/data/targets.jsonl').open())if x['client_id']==cid}
 trace=[x for x in csv.DictReader((trial/'capture/controller-timing.csv').open())if x['kind']=='3'and x['phase']=='3']
 if len(trace)!=len(rows):raise ValueError('Actual dispatch coverage differs')
 wires={}
 for x in map(json.loads,(trial/'capture/data/wire.jsonl').open()):
  if x['kind']=='TX'and x['can_id']in(1,2):wires.setdefault((x['can_id'],x['data_hex']),[]).append(x['received_steady']*1e-9)
 exposed=None
 for row,dispatch in zip(rows,trace):
  w=float(row['contact_weight'])
  for axis,a,suffix,limit in [('A',1,'a',.8),('B',2,'b',.64+.16*w)]:
   d=command_native(targets[a,int(dispatch['target_sequence_'+suffix])])
   if abs(d['bound']-float(row['headroom_'+axis+'_bound']))>1e-10:raise ValueError('Published command differs from replay')
   if axis=='B'and w==1 and int(row['reserve_B_changed']) and exposed is None:
    times=[t for t in wires.get((a,d['wire']),[])if float(dispatch['host_time'])<=t<=float(dispatch['host_time'])+.02]
    if times:exposed=dict(pair=int(row['index']),dispatch=float(dispatch['host_time']),host_TX=min(times),decoded=d)
 states=0;precommand_states=0
 for v in map(json.loads,(trial/'capture/data/bilateral.jsonl').open()):
  if v['controller_source']!=cid or v['phase']!=3 or v['output_inhibited']or not v['commands_ready']:continue
  m=v['message'];fields=dict(re.findall(r'(\w+)=([-+\w.]+)',m))
  if fields.get('native_center_reserve')!='1'or fields.get('added_global_velocity_invariant')!='0':raise ValueError('Active runtime identity diagnostics differ')
  if precommand_neutral_state(v,float(trace[0]['host_time'])):
   precommand_states+=1
   continue
  if fields.get('reserve_valid')!='1':raise ValueError('Active computed pair lacks valid diagnostics')
  for axis in ['A','B']:
   if not math.isfinite(float(fields['reserve_'+axis+'_D']))or float(fields['reserve_'+axis+'_D'])!=float(fields['reserve_'+axis+'_original_D'])or abs(int(fields['reserve_'+axis+'_code_change']))>1:raise ValueError('Invalid rounded active reserve diagnostic')
  states+=1
 if states==0:raise ValueError('No active diagnostic observations')
 return put(trial/'NATIVE-CENTER-RESERVE-REVIEW.json',dict(passed=True,at=time.monotonic(),source=ref(__file__),actual_performance=ref(trial/'WORK-SEQUENCE-PERFORMANCE.json'),actual_replay=ref(trial/'replay/ACTUAL-CONTROLLER-REVIEW.json'),actual_csv=ref(trial/'replay/replay.csv'),wire=ref(trial/'capture/data/wire.jsonl'),targets=ref(trial/'capture/data/targets.jsonl'),timing=ref(trial/'capture/controller-timing.csv'),states=ref(trial/'capture/data/bilateral.jsonl'),reserve=review,active_diagnostic_states=states,precommand_neutral_states=precommand_states,first_branch_host_TX=exposed,default_actual_mode=True,changed_branch_actually_host_transmitted=exposed is not None,**performance_scope(performance),scope='Exact original native D and one-code center reserve at original actual-sample budgets. Full-velocity envelope is diagnostic only; not calibrated torque or a stability theorem.',counterfactual_closed_loop_trajectory_claimed=False,new_hardware_credit=0,hardware_calls=0))
