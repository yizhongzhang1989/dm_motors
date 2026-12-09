"""Saved-only audit of a guardian failure before granting enable permission."""
import json
from pathlib import Path
import sys
from audit_ac_onset import read, ref, query, driver_timing_evidence


def audit(folder):
    p=Path(folder);r=p/'runtime'
    parent,c=read(p/'RESULT.json'),read(p/'config.json')
    records={role:read(r/(role+'-RECORDS.json')) for role in ('source','guardian')}
    results={role:read(r/(role+'-RESULT.json')) for role in records}
    g,s=records['guardian'],records['source'];gr,sr=results['guardian'],results['source']
    failed=read(r/'GUARDIAN-FAILED.json')
    assert parent['passed'] and c['virtual'] and c['separate_recorder'] and c['fault']=='guardian_before_arm'
    assert parent['config']==ref(p/'config.json') and not parent['actual_hardware_changed']
    for v in c['software'].values():assert ref(v['path'])==v
    assert failed['ready'] and not failed['armed'] and not (r/'GUARDIAN-ARMED.json').exists()
    assert 'injected guardian failure before ARM' in gr['problem'] and 'independent guardian failed' in sr['problem']
    cutoff=0
    for role,rec in records.items():
        result=results[role];closed=read(r/(role+'-CONTROL-CLOSED.json'))
        assert not result['passed'] and result['final_off'] and not result['fc']
        if role=='guardian':assert set(result['fd'])=={'1','3'}
        assert result['config_sha256']==parent['config']['sha256'] and result['source_sha256']==parent['runtime']['sha256']
        assert all(closed[k]==result[k] for k in ('passed','problem','final_off','fc','fd','tail_witness','config_sha256'))
        assert not rec['completed'] and not rec['physical'] and not rec['published'] and not rec['inputs']
        assert all(q['operation']==2 for q in rec['requests'])
        if role=='guardian' or rec['requests']:assert {q['axis'] for q in rec['requests']}=={1,2,3}
        cutoff=max(cutoff,closed['at'])
        if role=='guardian' or result['tail_witness'] is not None:
            for i in ('1','2','3'):
                assert result['tail_witness']['last'][i]-result['tail_witness']['origin'][i]>=2100000000
        for q in rec['requests']:
            replies=[v for v in rec['replies'] if v['axis']==q['axis'] and v['value']['client_id']=='session287-ac-onset-'+role and v['value']['request_id']==q['id']]
            assert len(replies)==1 and replies[0]['value']['success'] and 0<=replies[0]['at']-q['at']<=50000000
    rr,capture=read(r/'recorder-RESULT.json'),read(r/'recorder-RECORDS.json')
    ready,spawn=read(r/'RECORDER-READY.json'),read(p/'recorder-SPAWN.json')
    assert rr['passed'] and not rr['has_control_publishers'] and rr['config_sha256']==ready['config_sha256']==ref(p/'config.json')['sha256']
    assert rr['source_sha256']==c['software']['ac_onset_recorder.py']['sha256']
    assert ready['pid']==spawn['pid'] and ready['start_ticks']==spawn['start_ticks']
    assert capture['cutoff']==rr['cutoff']==cutoff and capture['last_completion']>=cutoff
    assert set(capture['last_physical'])=={'1','2','3'} and all(t>=cutoff for t in capture['last_physical'].values())
    key=lambda row:(row['axis'],row['value']['client_id'],row['value']['request_id'])
    captured={key(v):v['value'] for v in capture['control_replies']}
    observed={key(v):v['value'] for rec in records.values() for v in rec['replies']}
    asked={(q['axis'],'session287-ac-onset-'+role,q['id']) for role,rec in records.items() for q in rec['requests']}
    assert len(captured)==len(capture['control_replies']) and observed==captured and set(captured)==asked
    completions={v['value']['frame']['received_steady']:v['value'] for v in capture['completed']}
    assert len(completions)==len(capture['completed'])
    ids=[v['dispatch_id'] for v in completions.values()]
    assert all(b==a+1 for a,b in zip(ids,ids[1:]))
    for v in completions.values():
        f=v['frame'];assert not v['context']['present'] and f['data']!=[255]*7+[252]
        assert query(dict(id=f['can_id'],data=f['data'])) or f['data']==[255]*7+[253]
    for v in g['wire']:
        if v['kind']=='TX':
            assert query(v) or v['data']==[255]*7+[253]
            if v['ns'] in completions:
                f=completions[v['ns']]['frame'];assert f['can_id']==v['id'] and f['data']==v['data']
            else:assert query(v)
    truth=[v['value'] for v in capture['physical']]
    assert all(not v['enabled'] and v['motor_torque']==0. and v['velocity']==0. and not v['error'] and v['virtual_bus_confirmed'] and not v['rejected_commands'] for v in truth)
    for i in (1,2,3):
        lane=[v for v in truth if v['motor_id']==i];assert len(lane)>100 and all(v['position']==lane[0]['position'] for v in lane)
    stop=next(v['at'] for v in g['marks'] if v['label']=='STOP')
    assert failed['at']<=stop<=min(gr['fd'].values())<=max(gr['fd'].values())<=stop+20000000
    rx={v['ns']:v for v in g['wire'] if v['kind']=='RX'}
    for i in ('1','2','3'):
        for k in ('origin','last'):
            assert rx[gr['tail_witness'][k][i]]['data'][0]==int(i)
    for child in parent['children']:
        assert child['reaped'] and not Path('/proc',str(child['pid'])).exists()
        assert child['returncode']==(1 if child['name'] in records else 0)
    return dict(passed=True,parent=ref(p/'RESULT.json'),recorder=ref(r/'recorder-RECORDS.json'),
                driver=driver_timing_evidence(p),no_ENABLE_requests=True,no_FC=True,no_targets=True,
                all_physics_disabled=True,stop_to_both_FD_ms=(max(gr['fd'].values())-stop)*1e-6,
                hardware_admission=False)


if __name__=='__main__':
    folder,output=sys.argv[1:];result=audit(folder);result['auditor']=ref(__file__)
    with Path(output).open('x') as stream:json.dump(result,stream,indent=2)
    print(json.dumps(result))
