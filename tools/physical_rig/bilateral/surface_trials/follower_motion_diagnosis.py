"""Read-only B compact-position plateaus and decoded drive components.

These are observation-time descriptions, not physical stiction identification.
Compact plateaus and output81 plateaus are distinct sensor observations.
"""
import csv
import json
from pathlib import Path

import numpy as np

from loading_source_diagnosis import checked, command, feedback, reference, stats


def mit(payload, axis):
    raw = bytes.fromhex(payload)
    if raw == bytes((axis, 0, 0xcc, 0, 0, 0, 0, 0)):
        return None
    return command(payload)


def actual(trial, audit_path):
    audit = json.loads(audit_path.read_text())
    assert audit['finite_protocol_qualified']
    manifest = checked(audit['input_manifest'])
    assert Path(manifest['trial_directory']).resolve() == trial.resolve()
    names = ('data/feedback.jsonl', 'data/wire.jsonl', 'data/output_observations.jsonl')
    for name in names:
        assert manifest['files'][name] == reference(trial/name)
    samples = {i: [] for i in (1, 2, 3)}
    for row in map(json.loads, (trial/names[0]).open()):
        samples[row['axis']].append(row)
    tx, rx = [], {}
    for row in map(json.loads, (trial/names[1]).open()):
        if row['kind']=='TX' and row['can_id']==2:
            value = mit(row['data_hex'], 2)
            if value is not None:
                tx.append((row['received_steady']*1e-9, value))
        elif row['kind']=='RX' and row['can_id']==0:
            value = feedback(row['data_hex'])
            if value[0]==2:
                key = row['received_steady']
                assert key not in rx
                rx[key] = value[1:]
    matches = 0
    for row in samples[2]:
        stamp = round(row['receive_time']*1e9)
        hits = [rx[stamp+d] for d in (-1,0,1) if stamp+d in rx]
        if hits:
            assert len(hits)==1
            assert max(abs(np.asarray(hits[0])-[row['native_position'],row['velocity'],row['torque']]))<1e-10
            matches += 1
    assert matches>15000
    series = {i:np.asarray([[r[k] for k in ('receive_time','position','velocity','torque','feedback_count')]
                           for r in rows]) for i,rows in samples.items()}
    for values in series.values():
        assert np.all(np.diff(values[:,0])>0) and max(np.diff(values[:,0]))<.020
        assert np.all(np.diff(values[:,4])==1)
    obs = [r for r in map(json.loads,(trial/names[2]).open()) if r['axis']==2 and r['valid'] and r['state']==1]
    output = np.asarray([[r['rx_steady']*1e-9,r['output_position']] for r in obs])
    assert len(output)>1000 and np.all(np.diff(output[:,0])>0)
    assert all(r['sensor']=='output_encoder' and r['register_address']==81 and not r['device_sample_time_known'] for r in obs)
    return series,tx,output,audit['active_plan']['begin'],dict(audit=reference(audit_path),
        inputs={name:reference(trial/name) for name in names},B_raw_packet_matches=matches)


def model(case):
    config = json.loads((case/'case.json').read_text())
    summary = json.loads((case/'trace.csv.ac-contact-summary.json').read_text())
    assert summary['protocol_complete'] and summary['stop_confirmed']
    raw = {i:[] for i in (1,2,3)}
    for row in csv.DictReader((case/'trace.csv.rx.csv').open()):
        value = feedback(row['feedback_hex']);axis=value[0]
        raw[axis].append([int(row['application_delivery_tick'])/32000,*value[1:],int(row['sequence'])])
    series={}
    begin=summary['native_C']['stages'][2]['first_request']
    for axis,rows in raw.items():
        values=np.asarray(rows)
        # Exact same-time pre-GO frames remain saved. Only the supported GO
        # interval is used for these observations and must be strictly ordered.
        values=values[(values[:,0]>=begin-.01)&(values[:,0]<=begin+26.01)]
        assert np.all(np.diff(values[:,0])>0) and max(np.diff(values[:,0]))<.020
        values[:,1]=np.unwrap(values[:,1]*2*np.pi/25)*25/(2*np.pi)
        initial=config['initial_position_'+('abc'[axis-1])]
        values[:,1]+=round((initial-values[0,1])/25)*25
        series[axis]=values
    tx=[]
    for row in csv.DictReader((case/'trace.csv.events.csv').open()):
        if int(row['axis'])!=2:continue
        value=mit(row['command_hex'],2)
        if value is not None:tx.append((int(row['send_tick'])/32000,value))
    return series,tx,None,begin,dict(inputs={name:reference(case/name) for name in
        ('case.json','models.json','trace.csv.ac-contact-summary.json','trace.csv.rx.csv','trace.csv.events.csv')})


def analyze(series,tx,output,go,out,provenance):
    tx.sort(key=lambda row:row[0]);tt=np.asarray([r[0]for r in tx]);commands=np.asarray([r[1]for r in tx])
    b=series[2];mask=(b[:,0]>=go)&(b[:,0]<go+26);b=b[mask]
    t,q,v,reported=b[:,:4].T
    ix=np.searchsorted(tt,t,side='right')-1;assert min(ix)>=0
    held=commands[ix];age=t-tt[ix]
    assert max(age)<.020 and np.all(held[:,2]==0.) and np.all(abs(held[:,3]-778*5/4095)<1e-12)
    local=-held[:,3]*v;peer=held[:,3]*held[:,1];ff=held[:,4];native=local+peer+ff
    aligned={i:np.interp(t,values[:,0],values[:,1]) for i,values in series.items()}
    summary=[]
    for begin,sign in ((3,-1),(12,1),(21,-1)):
        inside=np.flatnonzero((t>=go+begin)&(t<go+begin+5))
        qt,qq=t[inside],q[inside];cuts=np.r_[0,np.flatnonzero(np.diff(qq)!=0)+1,len(qq)];plateaus=[]
        for lo,hi in zip(cuts[:-1],cuts[1:]):
            duration=qt[hi-1]-qt[lo]
            if duration<.040:continue
            j=inside[lo:hi];after=np.flatnonzero((t>t[j[-1]])&(t<=t[j[-1]]+.030))
            item=dict(begin=float(t[j[0]]-go),duration=float(duration),B_position=float(q[j[0]]),
                A_progress_mrad=float(sign*(aligned[1][j[-1]]-aligned[1][j[0]])*1000),
                C_progress_mrad=float(-sign*(aligned[3][j[-1]]-aligned[3][j[0]])*1000),
                native_signed=stats(sign*native[j]),reported_signed=stats(sign*reported[j]),
                feedforward_signed=stats(sign*ff[j]),peer_signed=stats(sign*peer[j]),local_signed=stats(sign*local[j]),
                native_first_last=(sign*native[j[[0,-1]]]).tolist(),
                reported_first_last=(sign*reported[j[[0,-1]]]).tolist(),
                after30ms_velocity_signed=stats(sign*v[after]),after30ms_progress_mrad=float(sign*(q[after[-1]]-q[j[-1]])*1000) if len(after)else None)
            if output is not None:
                o=output[(output[:,0]>=t[j[0]])&(output[:,0]<=t[j[-1]])]
                item['output81']=dict(samples=len(o),span_mrad=float(np.ptp(o[:,1])*1000) if len(o)else None,
                    delta_mrad=float(sign*(o[-1,1]-o[0,1])*1000) if len(o)>1 else None)
            plateaus.append(item)
        summary.append(dict(begin=begin,plateaus=plateaus,count=len(plateaus),
            total_duration=sum(x['duration']for x in plateaus),maximum_duration=max([x['duration']for x in plateaus],default=0.),
            native_signed=stats(sign*native[inside]),reported_signed=stats(sign*reported[inside]),
            velocity_signed=stats(sign*v[inside]),
            plateau_end_native=stats([x['native_first_last'][-1]for x in plateaus]),
            plateau_end_reported=stats([x['reported_first_last'][-1]for x in plateaus])))
    file=out/'follower-trace.csv'
    with file.open('x',newline='')as stream:
        writer=csv.writer(stream);writer.writerow(('time','A','B','C','B_velocity','B_reported_torque','B_native_estimate','B_native_local','B_native_peer','B_FF','TX_age'))
        writer.writerows(zip(t-go,aligned[1],q,aligned[3],v,reported,native,local,peer,ff,age))
    return dict(windows=summary,trace=reference(file),sources=provenance,script=reference(__file__),
        decoder=reference(Path(__file__).with_name('loading_source_diagnosis.py')),
        scope='Exact compact-code plateaus >=40ms, descriptive only. Earlier observed TX with received feedback; native estimates are not measured applied torque. Velocity-bin uncertainty alone is about0.0116Nm at this Kd. Actual output81 is separate and device sample time unknown. Model true rest/torque is not substituted for compact observation. No threshold change or friction identification.')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('kind',choices=('actual','model'));parser.add_argument('source',type=Path);parser.add_argument('out',type=Path);parser.add_argument('--audit',type=Path)
    args=parser.parse_args();args.out.mkdir()
    data=actual(args.source,args.audit)if args.kind=='actual'else model(args.source)
    result=analyze(*data[:4],args.out,data[4])
    with(args.out/'RESULT.json').open('x')as stream:json.dump(result,stream,indent=2,allow_nan=False)
    print(args.source.name,[(r['begin'],r['count'],round(r['maximum_duration'],3),r['plateau_end_native'])for r in result['windows']])
