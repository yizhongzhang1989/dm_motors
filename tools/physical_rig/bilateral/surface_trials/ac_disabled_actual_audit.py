"""Audit a recorded AC startup abort which never reached ARM or ENABLE."""
import argparse
import json
from pathlib import Path
from ac_independent_actual_audit import ref, rows


def final_disabled(after, recorded_tail_end):
    """Keep any later API STOP fallback explicit; it is outside wire coverage."""
    fresh=after['fresh']
    assert fresh
    fallback=after['fallback']
    final_request=recorded_tail_end
    if fallback:
        notices=[x for x in fallback if 'fresh_error' in x]
        stops=[x for x in fallback if 'port' in x]
        assert len(notices)==1 and len(stops)==3 and len(fallback)==4
        assert {x['port'] for x in stops}=={8081,8082,8088}
        assert all('error' not in x and x.get('reply',{}).get('message')==
            'Request sent, not yet confirmed. Check state.phase/status.' for x in stops)
        assert all(x['time']>=recorded_tail_end for x in fallback)
        final_request=max(x['time'] for x in stops)
    for port in ('8081','8082','8088'):
        item=fresh['snapshot'][port];s=item['state']
        assert item['connected'] and s['ready'] and s['phase']==s['status']==0
        assert not any(s[k] for k in ('target_active','active_source','control_owner','task_active','host_fault','device_fault'))
        assert not any(item[k] for k in ('armed','has_control','control_busy'))
        assert final_request<s['feedback_receive_time']<=fresh['checked_at']
        assert fresh['checked_at']-s['feedback_receive_time']<.020
    return dict(used=bool(fallback),records=fallback,final_disabled_checked_at=fresh['checked_at'],
        scope='API STOP requests, if present, occurred after independently recorded tails. Final fresh disabled state is verified; those later requests are not independently wire-confirmed by this recording.')


def audit(trial, execution, output):
    trial,execution=Path(trial),Path(execution)
    parent=json.loads((trial/'RESULT.json').read_text())
    monitor=json.loads((trial/'monitor-result.json').read_text())
    wire=rows(trial/'data/wire.jsonl');fb=rows(trial/'data/feedback.jsonl')
    controls=rows(trial/'data/control.jsonl')
    assert parent['proof']['armed'] is None and monitor['proof']['armed'] is None
    assert not any(x['kind']==2 and x['operation']==1 for x in controls)
    selected=[x for x in wire if x['kind']=='TX' and x['can_id'] in (1,2,3)]
    assert selected and all(x['data_hex']=='fffffffffffffffd' for x in selected)
    raw={(bytes.fromhex(x['data_hex'])[0],x['received_steady']):x for x in wire
         if x['kind']=='RX' and x['can_id']==0}
    tails={};recording_gaps=[]
    for role,observer in [('parent',parent),('monitor',monitor)]:
        o=observer['proof']['off'];lo,hi=o['tail_started'],o['tail_finished']
        assert hi-lo>=2 and o['failure'] is None
        tails[role]=dict(start=lo,end=hi,duration=hi-lo,axes={})
        for a in (1,2,3):
            samples=[r for r in fb if r['axis']==a and lo-.020<=r['receive_time']<=hi+.020]
            assert samples
            covered=samples[0]['receive_time']<=lo+.020 and samples[-1]['receive_time']>=hi-.020
            if not covered:
                recording_gaps.append(dict(role=role,axis=a,required=[lo,hi],
                    available=[samples[0]['receive_time'],samples[-1]['receive_time']]))
            assert max(y['receive_time']-x['receive_time']for x,y in zip(samples,samples[1:]))<.020
            for r in samples:
                assert not r['target_active']
                ns=round(r['receive_time']*1e9)
                matched=next((raw[(a,ns+d)]for d in (-1,0,1)if(a,ns+d)in raw),None)
                if matched is None:
                    raw_times=[stamp for axis,stamp in raw if axis==a]
                    assert ns<min(raw_times) or ns>max(raw_times), 'Unmatched interior raw sample'
                    recording_gaps.append(dict(role=role,axis=a,unmatched_raw_boundary_ns=ns))
            tails[role]['axes'][str(a)]=dict(samples=len(samples),recording_covers_tail=covered)
    before=json.loads((execution/'BEFORE.json').read_text())
    after=json.loads((execution/'AFTER.json').read_text())
    fallback=final_disabled(after,max(x['end'] for x in tails.values()))
    assert all(abs(after['fresh']['snapshot'][p]['state']['position']-before['snapshot'][p]['state']['position'])
               <=25/65535+1e-8 for p in ('8081','8082','8088'))
    assert all(not x['signals'] for x in parent['children'].values())
    result=dict(source=ref(__file__),armed=False,enable_requests=0,axis_MIT_or_FC=0,
        raw_FD=len(selected),tails=tails,recording_gaps=recording_gaps,
        independent_recording_covers_both_tails=not recording_gaps,
        no_fallback_stop=not fallback['used'],fallback=fallback,position_unchanged_within_one_bin=True,
        parent_failure=parent['proof']['failure'],monitor_failure=monitor['proof']['failure'],
        references={str(p):ref(p)for p in (trial/'RESULT.json',trial/'monitor-result.json',
                    trial/'data/wire.jsonl',trial/'data/feedback.jsonl',trial/'data/control.jsonl',
                    execution/'BEFORE.json',execution/'AFTER.json')},
        scope='No ARM or ENABLE. Disabled raw/typed tails only; no motion or release qualification.')
    with Path(output).open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:result[k]for k in ('armed','enable_requests','axis_MIT_or_FC','raw_FD')}))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--trial',required=True);p.add_argument('--execution',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();audit(a.trial,a.execution,a.output)
