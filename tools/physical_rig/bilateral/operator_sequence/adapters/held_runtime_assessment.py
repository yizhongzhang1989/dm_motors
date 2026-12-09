"""Independent original direct-held endpoint/withdrawal and scheduler proof replay."""
from pathlib import Path
import json,sys,time,copy,importlib.util
from workflow_common import read,ref

def assess_runtime(A,c):
    A=Path(A)
    c=dict(c,**read(c['held_runtime_requirements']))
    p=read(A/'capture/result.json');m=read(A/'capture/monitor-result.json');source=read(A/'capture/producer-summary.json')
    assert p['execution_complete'] and p['failure'] is None and p['cleanup_errors']==[] and m['success'] and m['failure']is None and source['success'] and source['actual_duration']>=26
    supervisor=Path(c['runtime_build']['path']).parent/'active/supervisor';sys.path.insert(0,str(supervisor))
    spec=importlib.util.spec_from_file_location('actual_saved_monitor',supervisor/'monitor/stop_monitor.DRAFT.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    from fixed_c_endpoint_proof import Registration,EndpointWitness
    from witnessed_loaded_release import ReleaseBinding
    from source_clock_interval import overlaps
    saved=m['C26'];wd=saved['withdrawal_confirmed'];end=saved['plan_started']+26;w=m['endpoint_lane']['evidence']['current']
    witness=EndpointWitness(Registration(**w['registration']),'independent_monitor');witness.status(w['armed']['data'],w['armed']['observed_ns']);witness.bind_start(w['go_ns'],w['registration']['start_ns'])
    for kind,item in sorted([('status',w['written']),('completion',w['completion'])],key=lambda x:x[1]['observed_ns']):
     if kind=='status':witness.status(item['data'],item['observed_ns'])
     else:witness.completed(item['row'],item['observed_ns'])
    identities={int(k):v['identity']for k,v in m['origins'].items()}
    proof=module.C26Proof(saved['sources']['1'],saved['sources']['3'],identities,w['registration']['epoch'],saved['created'],{a:dict(position=m['origins'][str(a)]['origin'],tolerance=25/65535)for a in (1,3)},release_face='positive_p82_load60_loaded_release26',detect_motion=False,evidence_role='independent_monitor')
    proof.attach_endpoint_witness(witness);proof.plan_started=saved['plan_started'];proof.binding=ReleaseBinding(proof.plan_started,evidence_deadline=.008);proof.binding.transition(saved['release_binding']['first_transition']);assert proof.binding.report()==saved['release_binding']
    for k in ['neutral_request','neutral_reply']:setattr(proof,k,copy.deepcopy(saved[k]))
    proof.zero_candidate=copy.deepcopy(wd['first_zero']);proof._advance_withdrawal(wd['confirmed_at']);assert proof.failure is None and proof.withdrawal_confirmed==wd
    f=m['final_sample_chronology'];snap=f['raw_snapshot'];assert f['failure']is None and len(f['rows'])<=2
    results=[]
    if f['rows']:
     assert snap['result']=='confirmed'
     obj=module.FinalSampleChronology(identities[3]);obj.rx.extend(copy.deepcopy(snap['rx']));obj.tx.extend(copy.deepcopy(snap['tx']));obj.rows=copy.deepcopy(f['rows'])
     for row in f['rows']:
      exact=obj.prove(proof,row,row['evidence']['proved_at']);assert exact==row['evidence']
      results.append(dict(sample=row['sample'],callback=row['callback'],proved_at=row['evidence']['proved_at'],exact_saved_callback_and_raw_replay_matches=True,proved_after_endpoint_ms=(row['evidence']['proved_at']-end)*1000))
    else:assert snap is None
    after_zero=wd['source_publication_interval']['lower']>saved['first_raw_zero']
    assert 0<=saved['first_raw_zero']-end<=.004 and 0<=wd['confirmed_at']-end<=.008
    rt=p['parent_runtime_scheduling'];request=rt['request'];pid=str(rt['pid']);assert rt['entered'] and rt['left'] and request['returncode']==0 and request['child_exit_confirmed'] and request['completion_observed']<=request['deadline']
    assert rt['after'][pid]['affinity']==[15] and rt['after'][pid]['policy']==1073741826 and rt['after'][pid]['priority']==1 and rt['rttime']==[100000,100000]
    assert rt['after_leave'][pid]['affinity']==rt['before'][pid]['affinity'] and rt['after_leave'][pid]['priority']==0 and rt['after_leave'][pid]['policy']==1073741824
    for tid,row in rt['before'].items():
     if tid!=pid:assert rt['after'][tid]==row and rt['after_leave'][tid]==row
    child=request['busctl_identity'];assert child['affinity']==rt['requester_cpus']==list(range(15)) and child['policy']==child['priority']==0 and rt['requester_launcher']==c['requester_launcher']
    return dict(passed=True,source=ref(__file__),runtime=c['runtime_build'],parent=ref(A/'capture/result.json'),monitor=ref(A/'capture/monitor-result.json'),producer=ref(A/'capture/producer-summary.json'),original_zero_deadline_passed=True,original_withdrawal_deadline_passed=True,exact_withdrawal_replay=True,final_sample_rows=results,source_complete_26s=True,parent_main_CPU_priority_and_watchdog_exact=True,parent_normal_scheduling_restored=True,requester_reaped=True,raw_zero_after_endpoint_ms=(saved['first_raw_zero']-end)*1000,withdrawal_confirmed_after_endpoint_ms=(wd['confirmed_at']-end)*1000,hardware_admission=False)
