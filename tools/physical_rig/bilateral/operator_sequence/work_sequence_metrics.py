"""Observed work intervals and temperatures; never infer enabled time from plans."""
from pathlib import Path
import argparse,hashlib,json,math,statistics


def reference(path):
    path=Path(path).resolve()
    return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def merge(intervals):
    result=[]
    for start,end in intervals:
        if end<=start:continue
        if result and start<=result[-1][1]:result[-1][1]=max(result[-1][1],end)
        else:result.append([start,end])
    return result


def intersect(left,right):
    i=j=0;out=[]
    while i<len(left) and j<len(right):
        start=max(left[i][0],right[j][0]);end=min(left[i][1],right[j][1])
        if end>start:out.append([start,end])
        if left[i][1]<right[j][1]:i+=1
        else:j+=1
    return merge(out)


def enabled_intervals(samples,max_gap):
    if not math.isfinite(max_gap) or not 0<max_gap<=.020:raise ValueError('Existing at-most20ms coverage bound required')
    intervals=[];gaps=[]
    for previous,current in zip(samples,samples[1:]):
        dt=current[0]-previous[0]
        if not 0<dt:raise ValueError('Raw feedback order/identity changed')
        if dt>max_gap:gaps.append([previous[0],current[0]])
        elif previous[1]==current[1]==1:intervals.append([previous[0],current[0]])
    return merge(intervals),gaps


def duration(intervals):return sum(end-start for start,end in intervals)


def capture(trial,max_gap=.020):
    trial=Path(trial);path=trial/'capture/data/wire.jsonl'
    source=json.loads((trial/'capture/producer-summary.json').read_text())
    start,end=source['started'],source['ended']
    if not source['success'] or not math.isfinite(start) or not start<end:raise ValueError('Successful actual source interval required')
    axes={axis:[] for axis in (1,2,3)};duplicates=0
    with path.open()as stream:
        for line in stream:
            row=json.loads(line)
            if row['kind']!='RX' or row['can_id']!=0 or row['length']!=8:continue
            data=bytes.fromhex(row['data_hex'])
            if len(data)!=8 or data[0]&15 not in axes:continue
            # Same explicit compact/register discriminator as retained owners.
            if data[1]==0 and data[2] in (51,85,170):continue
            axis=data[0]&15;status=data[0]>>4
            if row.get('error') or row.get('fd') or row.get('rtr') or row.get('extended'):
                raise ValueError('Malformed selected compact feedback')
            value=(row['received_steady']*1e-9,status,data[6],data[7])
            if not math.isfinite(value[0]) or value[0]<=0:raise ValueError('Invalid actual feedback clock')
            if axes[axis] and value[0]==axes[axis][-1][0]:
                if value!=axes[axis][-1]:raise ValueError('Conflicting same-time raw feedback')
                duplicates+=1;continue
            axes[axis].append(value)
    summaries={};intervals={}
    for axis,samples in axes.items():
        if len(samples)<2:raise ValueError('Missing raw axis coverage')
        intervals[axis],gaps=enabled_intervals(samples,max_gap)
        buckets={}
        for t,status,mos,rotor in samples:
            buckets.setdefault(int(t-start),[]).append((mos,rotor))
        medians=[dict(source_relative_second=k,mos=statistics.median(x[0]for x in v),rotor=statistics.median(x[1]for x in v))for k,v in sorted(buckets.items())]
        limit=48 if axis==3 else 50
        summaries[str(axis)]=dict(samples=len(samples),first=samples[0][0],last=samples[-1][0],
            enabled_s=duration(intervals[axis]),enabled_intervals=intervals[axis],uncovered_gaps=gaps,
            statuses=sorted(set(x[1]for x in samples)),
            maximum_mos_C=max(x[2]for x in samples),maximum_rotor_C=max(x[3]for x in samples),
            temperature_abort_at_C=limit,temperature_below_limit=all(max(x[2],x[3])<limit for x in samples),
            temperature_per_second_medians=medians)
    bilateral=intersect(intervals[1],intervals[2])
    driven=intersect(intersect(bilateral,intervals[3]),[[start,end]])
    return dict(source=reference(__file__),wire=reference(path),producer=reference(trial/'capture/producer-summary.json'),
        actual_source_start=start,actual_source_end=end,actual_source_s=end-start,
        bilateral_enabled_s=duration(bilateral),bilateral_enabled_intervals=bilateral,
        driven_work_enabled_s=duration(driven),driven_work_enabled_intervals=driven,
        axes=summaries,exact_duplicate_rows_removed=duplicates,maximum_covered_gap_s=max_gap,
        temperatures_passed=all(v['temperature_below_limit']for v in summaries.values()),
        full_sequence_credit=0,nominal_source_duration_used_as_credit=False,
        scope='Intervals bracketed by status1 raw samples on A/B/C, gap<=20ms, clipped to actual main source start/end. No extension across transitions, gaps or capture boundaries. A/B-only release-tail time reported separately.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--trial',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    result=capture(a.trial)
    with Path(a.output).open('x')as stream:json.dump(result,stream,indent=2,allow_nan=False);stream.write('\n')
    print(json.dumps({k:result[k]for k in ['actual_source_s','bilateral_enabled_s','driven_work_enabled_s','temperatures_passed']}))
