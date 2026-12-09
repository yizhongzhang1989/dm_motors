"""Offline separation of native-query clocks and driver/state delivery clocks."""
import argparse
import json
from pathlib import Path
from ac_independent_actual_audit import ref, rows


def metrics(values):
    values=sorted(values)
    if not values:return None
    return dict(count=len(values),p50=values[(len(values)-1)//2],
                p99=values[int((len(values)-1)*.99)],maximum=values[-1])


def audit(trial, output):
    trial=Path(trial);data=trial/'data'
    parent=json.loads((trial/'RESULT.json').read_text())
    failure=parent['proof']['failure_evidence'];assert failure
    fault=failure['observed'];lo,hi=fault-.040,fault+.040
    native=rows(data/'observations.jsonl');submissions=rows(data/'optional_submissions.jsonl')
    feedback=rows(data/'feedback.jsonl');state=rows(data/'state.jsonl')
    detailed=[]
    for r in native:
        if not r['tx_steady']:continue
        matches=[s for s in submissions if s['frame']['data']==[r['axis'],0,51,80,0,0,0,0]
                 and s['priority']==3 and not s['active'] and s['epoch']==r['bus_epoch']
                 and r['requested_steady']<=s['sent_steady']<=r['tx_steady']]
        assert len(matches)==1,'Missing or ambiguous optional submission'
        s=matches[0];assert r['requested_steady']<=s['sent_steady']<=r['tx_steady']<=r['rx_steady']<=r['completed_steady']
        detailed.append(dict(axis=r['axis'],observation_id=r['observation_id'],valid=r['valid'],
            requested=r['requested_steady']*1e-9,complete=r['completed_steady']*1e-9,callback=r['host_time'],
            request_to_submission_ms=(s['sent_steady']-r['requested_steady'])*1e-6,
            submission_to_TX_ms=(r['tx_steady']-s['sent_steady'])*1e-6,
            TX_to_RX_ms=(r['rx_steady']-r['tx_steady'])*1e-6,
            RX_to_complete_ms=(r['completed_steady']-r['rx_steady'])*1e-6,
            complete_to_recorder_ms=(r['host_time']-r['completed_steady']*1e-9)*1000,
            submission_to_recorder_ms=(s['host_time']-s['sent_steady']*1e-9)*1000))
    axes={}
    for a in(1,3):
        nr=[r for r in detailed if r['axis']==a and r['valid']]
        fs=[r for r in feedback if r['axis']==a and lo<=r['receive_time']<=hi]
        ss=[r for r in state if r['axis']==a and lo<=r['host_time']<=hi]
        axes[str(a)]=dict(
            native_valid_metrics={k:metrics([r[k]for r in nr])for k in nr[0]if k.endswith('_ms')},
            native_at_failure=[r for r in detailed if r['axis']==a and lo<=r['requested']<=hi],
            completed_before_failure_delivered_after=[r for r in nr if r['complete']<fault<r['callback']],
            feedback_at_failure=[{k:r[k]for k in('feedback_count','receive_time','host_time','target_active','applied_target_sequence')}for r in fs],
            state_at_failure=[{k:r[k]for k in('host_time','feedback_count','feedback_receive_time','control_cycle_count','period_ms','accepted_target_sequence','target_active')}for r in ss])
    result=dict(source=ref(__file__),dependency=ref(Path(__file__).with_name('ac_independent_actual_audit.py')),
        failure=failure,parent_failure=parent['proof']['failure'],axes=axes,
        artifacts={p.name:ref(p)for p in [trial/'RESULT.json',data/'observations.jsonl',data/'optional_submissions.jsonl',data/'feedback.jsonl',data/'state.jsonl']},
        scope='Offline clock separation only. Completed-to-recorder includes publication, middleware, scheduling and recorder dispatch; it does not identify a publish call duration. Acquisition timestamps of buffered feedback do not date driver processing or device application. No qualification is granted by late data.')
    with Path(output).open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({a:v['completed_before_failure_delivered_after']for a,v in axes.items()}))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--trial',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();audit(a.trial,a.output)
