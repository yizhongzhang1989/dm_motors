"""Offline timing/coverage analysis of private production-driver diagnostics."""
import argparse
from bisect import bisect_right
import csv
import gzip
import hashlib
import json
from pathlib import Path


def ref(path):
    p=Path(path).resolve();return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def stats(values):
    v=sorted(values)
    if not v:return None
    return dict(count=len(v),p50=v[(len(v)-1)//2],p99=v[int((len(v)-1)*.99)],maximum=v[-1],over20=sum(x>20 for x in v))


def stop_ordering(rows,result):
    end=next(x['time']for x in result['events']if x['kind']=='OFF_TAIL_END');lo=end-2.
    operations={x['axis']:x for x in result['events']if x['kind']=='operation'and x['code']==2}
    axes={}
    for a in(1,2,3):
        tx=[r for r in rows if r['kind']=='TX'and r['id']==a]
        fds=[r for r in tx if r['data']=='fffffffffffffffd']
        fcs=[r for r in tx if r['data']=='fffffffffffffffc']
        mit=[r for r in tx if r['data']not in('fffffffffffffffc','fffffffffffffffd')]
        assert fds and len(fcs)==(0 if a==2 else 1),'Unexpected simulated FC/FD counts'
        assert not any(r['data'].startswith('ffffffffffffff')for r in mit),'Unexpected special operation'
        fd=fds[0]['acquired'];assert not any(r['acquired']>fd for r in mit),'MIT after first FD'
        if a==2:assert not mit,'B MIT'
        raw=[]
        for r in rows:
            if r['kind']!='RX' or r['id']!=0:continue
            b=bytes.fromhex(r['data'])
            if len(b)==8 and b[0]&15==a and not(b[1]==0 and b[2]in(51,85,170)):raw.append((r,b[0]>>4))
        raw.sort(key=lambda x:x[0]['acquired']);times=[r['acquired']for r,_ in raw]
        begin=bisect_right(times,lo)-1;finish=bisect_right(times,end)+1
        assert begin>=0;selected=raw[begin:finish]
        assert selected[-1][0]['acquired']>=end-.020 and all(status==0 for _,status in selected)
        assert max(y[0]['acquired']-x[0]['acquired']for x,y in zip(selected,selected[1:]))<.020
        typed=[r for r in rows if r['kind']=='feedback'and r['axis']==a and lo<=r['acquired']<=end]
        assert typed and all(not r['active']and 0<=r['callback']-r['acquired']<.020 for r in typed)
        ns={round(r['acquired']*1e9)for r,_ in selected}
        assert all(any(round(r['acquired']*1e9)+d in ns for d in(-1,0,1))for r in typed)
        axes[str(a)]=dict(enable=len(fcs),fd=len(fds),MIT=len(mit),
            after_publish_event_to_FD_ms=(fd-operations[a]['time'])*1000,
            disabled_raw_samples=len(selected),inactive_typed_samples=len(typed))
    return dict(axes=axes,tail_begin=lo,tail_end=end,
        scope='Simulated final stop ordering and acquired timestamp/status checks only; operation event is after publish, not request onset. No full payload equality, C26 zero/hold/FD deadlines, independent fault stop or physical qualification.')


def analyze(folder,output):
    folder=Path(folder);result=json.loads((folder/'RESULT.json').read_text())
    assert result['private_domain']==209 and result['hardware_admission']is False
    events={r['kind']:r['time']for r in result['events']if r['kind']!='operation'}
    start,end=events['ACTIVE_START'],events['ACTIVE_END']
    windows={'active':(start,end)}
    if result['pause']:
        pause=result['pause'];windows.update(before_pause=(start+1,pause['start']),
            paused=(pause['start'],pause['end']),recovered=(pause['end']+1,end))
    producers={};roles={};stops={};artifacts=[folder/'RESULT.json']
    for a in(1,3):
        p=folder/f'producer{a}'/'RESULT.json';d=json.loads(p.read_text());artifacts.append(p)
        rs=d['records'];assert [r['sequence']for r in rs]==list(range(1,len(rs)+1))
        producers[str(a)]=dict(error=d['error'],commands=len(rs),missed_schedule_slots=d['missed_schedule_slots'],
            effective_Hz=(len(rs)-1)/(rs[-1]['before']-rs[0]['before']),
            publish_ms=stats([(r['after']-r['before'])*1000 for r in rs]),
            inter_command_ms=stats([(y['before']-x['before'])*1000 for x,y in zip(rs,rs[1:])]))
    for role in('observer','independent'):
        p=folder/role/'trace.jsonl.gz';artifacts.append(p)
        rows=[json.loads(l)for l in gzip.open(p,'rt')];roles[role]={}
        stops[role]=stop_ordering(rows,result)
        for label,(lo,hi)in windows.items():
            selected=[r for r in rows if lo<=r['callback']<hi];axes={}
            for a in(1,2,3):
                all_valid=[r for r in rows if r['kind']=='native' and r['axis']==a and r['valid']
                           and r['source']==f'private_pipeline_{a}']
                prior=[r for r in all_valid if r['callback']<=lo]
                in_window=[r for r in all_valid if lo<r['callback']<=hi]
                ending=[r for r in all_valid if r['callback']<=hi]
                coverage=None
                if a!=2:
                    linked=(prior[-1:]if prior else [])+in_window
                    holds=[(y['callback']-x['rx']*1e-9)*1000 for x,y in zip(linked,linked[1:])]
                    if ending:holds.append((hi-ending[-1]['rx']*1e-9)*1000)
                    coverage=dict(first_available_after_start_ms=0. if prior else
                        (in_window[0]['callback']-lo)*1000 if in_window else None,
                        age_at_end_ms=(hi-ending[-1]['rx']*1e-9)*1000 if ending else None,
                        held_age_ms=stats(holds),sample_exists_at_start=bool(prior),
                        note='Includes window boundaries; no sample or delayed first acquisition is not a pass.')
                fb=[r for r in selected if r['kind']=='feedback' and r['axis']==a]
                ns=[r for r in selected if r['kind']=='native' and r['axis']==a]
                valid=[r for r in ns if r['valid']]
                replies=[r for r in selected if r['kind']=='reply' and r['axis']==a and r['reply_kind']==11]
                targets=[r for r in selected if r['kind']=='target' and r['axis']==a]
                raw=[]
                for r in selected:
                    if r['kind']!='RX' or r['id']!=0:continue
                    b=bytes.fromhex(r['data'])
                    if len(b)==8 and b[0]&15==a and not(b[1]==0 and b[2]in(51,85,170)):raw.append(r)
                axes[str(a)]=dict(feedback_samples=len(fb),feedback_age_ms=stats([(r['callback']-r['acquired'])*1000 for r in fb]),
                    feedback_count_gaps=[(x['count'],y['count'])for x,y in zip(fb,fb[1:])if y['count']!=x['count']+1],
                    raw_feedback_age_ms=stats([(r['callback']-r['acquired'])*1000 for r in raw]),
                    native_valid=len(valid),native_invalid=len(ns)-len(valid),
                    native_window_coverage=coverage,
                    native_age_ms=stats([(r['callback']-r['rx']*1e-9)*1000 for r in valid]),
                    native_request_TX_ms=stats([(r['tx']-r['requested'])*1e-6 for r in valid]),
                    native_RX_complete_ms=stats([(r['completed']-r['rx'])*1e-6 for r in valid]),
                    native_complete_callback_ms=stats([(r['callback']-r['completed']*1e-9)*1000 for r in valid]),
                    native_RX_gap_ms=stats([(y['rx']-x['rx'])*1e-6 for x,y in zip(valid,valid[1:])]),
                    native_available_gap_ms=stats([(y['callback']-x['rx']*1e-9)*1000 for x,y in zip(valid,valid[1:])]),
                    targets=len(targets),target_sequence_gaps=[(x['sequence'],y['sequence'])for x,y in zip(targets,targets[1:])if y['sequence']!=x['sequence']+1],
                    replies=len(replies),negative_replies=[r for r in replies if not r['success']],reply_age_ms=stats([r['source_age']*1000 for r in replies]))
            roles[role][label]=dict(start=lo,end=hi,axes=axes)
    hooks=[]
    for p in (folder/'hooks').glob('*.csv'):
        artifacts.append(p);lines=p.read_text().splitlines();footer=dict(s.split('=')for s in lines[-1][2:].split())
        assert footer['overflow']=='0' and footer['active_events']=='0'
        rs=list(csv.DictReader(lines[:-1]));assert len(rs)==int(footer['count'])
        for r in rs:
            if int(r['kind'])==1:continue # event_service lifetime is not a stall
            r.update(pid=int(p.stem),duration_ms=(int(r['after_ns'])-int(r['before_ns']))*1e-6,
                cpu_ms=(int(r['cpu_after_ns'])-int(r['cpu_before_ns']))*1e-6)
            if r['duration_ms']>=1.:hooks.append(r)
    summary=dict(source=ref(__file__),fixture_error=result['error'],producers=producers,roles=roles,simulated_stop_ordering=stops,
        slow_calls=sorted(hooks,key=lambda r:r['duration_ms'],reverse=True),artifacts=[ref(p)for p in artifacts],
        scope='Private timing/coverage only. Paused observer data are knowingly stale; inspect independent separately. Available-gap is successive callback minus previous native RX, not a hard-real-time guarantee. This simple software CAN device is not physical-equivalent, and this analysis grants no hardware admission or mechanical qualification.')
    with Path(output).open('x')as f:json.dump(summary,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(dict(fixture_error=result['error'],slow_calls=len(hooks),
        independent_active={a:{k:v[k]for k in('feedback_age_ms','native_age_ms','native_available_gap_ms')}for a,v in roles['independent']['active']['axes'].items()})))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--folder',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();analyze(a.folder,a.output)
