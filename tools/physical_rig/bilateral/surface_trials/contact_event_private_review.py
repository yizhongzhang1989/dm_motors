"""Independent saved review of the private event-chain timing and failures."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

from large_release_measure import ref
from contact_release_margin import margin_packets


def review(root):
    root=Path(root);rows=[]
    for case in ('normal','late_event','missing_packet','late_zero'):
        d=root/case;result=json.loads((d/'RESULT.json').read_text())
        assert result['error'] is None and result['producer_returncode']==0 and all(v==0 for v in result['children'].values())
        for key in ('script','source','binary','plan'):assert ref(result[key]['path'])==result[key]
        actors={role:json.loads((d/(role+'.json')).read_text()) for role in ('parent','monitor','driver','recorder')}
        producer=json.loads((d/'producer-summary.json').read_text())
        commands=[json.loads(line) for line in (d/'commands.jsonl').open()]
        neutral=[r for r in commands if r['phase']=='neutral']
        assert len(neutral)==1 and commands[-1]==neutral[0]
        assert producer['success'] and producer['reason']=='moving_release' and producer['axes']['3']['neutral_dds_acked']
        parent=actors['parent'];event=parent['parent_result']['moving_release_event'];end=event['host_time']
        assert producer['release_trigger']==end and 0<=neutral[0]['monotonic_before']-end<=.004
        assert end<=parent['parent_result']['moving_release_dispatched']<=end+.004
        assert sum(r['type']=='C_MOVING_RELEASE_DISPATCH' for r in parent['events'])==1
        for role,a in actors.items():
            assert not a['errors'] and len(a['controls'])==1
            assert [r[0] for r in a['targets']]==list(range(1,producer['axes']['3']['last_sequence']+1))
        observers={}
        for role in ('parent','monitor'):
            a=actors[role];p=a['proof'];binding=p['release_binding'];verified=binding['verified'];confirmed=p['withdrawal_confirmed']
            success=case=='normal' or role=='parent' and case in ('late_event','missing_packet')
            if success:
                assert p['failure'] is None and a['stop_reason'] is None and binding['failure'] is None
                assert verified is not None and verified['event']==event and confirmed is not None
                assert confirmed['independent_motion']==verified
                assert end<=verified['verified_at']<=confirmed['confirmed_at']<=end+.004
                assert end<=confirmed['source_publication']<=confirmed['first_zero']['time']<=confirmed['first_zero']['observed_at']<=confirmed['confirmed_at']
                assert all(end<=confirmed[k]<=confirmed['confirmed_at'] for k in ('request_seen','reply_seen'))
                for axis in (1,2,3):
                    v=verified['packets'][str(axis)]
                    selected=[r for r in a['packets'] if r['motor_id']==axis and v['first_sequence']<=r['feedback_count']<=v['last_sequence']]
                    assert [r['feedback_count'] for r in selected]==list(range(v['first_sequence'],v['last_sequence']+1))
                    assert all(r['absolute_position_valid'] and r['target_active'] for r in selected)
                    assert (selected[-1]['position']-selected[0]['position'])*1000==event['axes'][str(axis)]['delta_mrad']
                    pair=margin_packets([SimpleNamespace(sequence=r['feedback_count'],receive_time=r['receive_time'],position=r['position']) for r in selected],end,1 if axis!=3 else -1)
                    assert pair==verified['motion_margin'][str(axis)]
                observers[role]=dict(binding_ms=(verified['verified_at']-end)*1000,
                    complete_evidence_ms=(confirmed['confirmed_at']-end)*1000,zero_observed_ms=(confirmed['first_zero']['observed_at']-end)*1000)
            else:
                assert p['failure'] is not None and a['stop_reason'] is not None and confirmed is None
                expected={'late_event':'lacks event notification','missing_packet':'missing or gapped','late_zero':'unproved by event+4ms'}[case]
                assert expected in p['failure'],p['failure']
                if case=='missing_packet':
                    seq=a['skipped'];assert seq is not None
                    claim=event['axes']['1'];assert claim['last_feedback_count']-claim['samples']+1<=seq<=claim['last_feedback_count']
                observers[role]=dict(expected_failure=p['failure'])
        rows.append(dict(case=case,passed=True,source_publication_ms=(neutral[0]['monotonic_before']-end)*1000,
            observers=observers,files={p.name:ref(p) for p in [d/'RESULT.json',d/'producer-summary.json',d/'commands.jsonl',*(d/(role+'.json') for role in actors)]}))
    return dict(rows=rows,passed=True,script=ref(__file__),hardware_admission=False,
        scope='Private prepared-state event-to-neutral chain. Selected packet intervals checked from each actor window; initial near-face packet and full native/startup/FD/stop are not independently captured by this fixture. No CAN or physical-zero latency claim.')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('output',type=Path);args=p.parse_args()
    result=review(args.root);text=json.dumps(result,indent=2,allow_nan=False)
    with args.output.open('x') as f:f.write(text+'\n')
    print(json.dumps([{k:v for k,v in r.items() if k!='files'} for r in result['rows']],indent=2))
