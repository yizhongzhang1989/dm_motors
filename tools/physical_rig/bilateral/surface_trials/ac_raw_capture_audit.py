"""Offline raw IPC coverage; no motor I/O or general physical qualification."""
import argparse
from bisect import bisect_right
import hashlib
import json
from pathlib import Path
from ac_raw_capture import decode_capture


def ref(path):
    p=Path(path).resolve()
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def observer_wire(report):
    wire=[];sources={}
    for key in ('rx','tx'):
        helper=report['closure']['raw'][key]
        if helper['returncode']!=0 or helper['read_failure'] is not None:
            raise ValueError('Raw helper failed; its retained prefix cannot qualify a complete window')
        capture=helper['capture']
        if not capture or capture['records']!=helper['received']:
            raise ValueError('Capture absent or differs from delivered helper count')
        decoded=decode_capture(capture,key.upper())
        wire.extend(decoded);sources[key]=dict(capture=capture,helper_pid=helper['pid'])
    wire.sort(key=lambda r:r['host_ns'])
    return wire,sources


def match_window(wire,feedback,lo,hi):
    """Require every recorded typed sample through the closed endpoint, plus a preceding edge. A later acquisition after observer closure is not part of this window."""
    if not lo<hi:
        raise ValueError('Empty protected interval')
    raw={}
    for r in wire:
        b=bytes.fromhex(r['data_hex'])
        if (r['kind']=='RX' and r['can_id']==0 and len(b)==8 and (b[0]&15)in(1,2,3)
                and not (b[1]==0 and b[2]in(0x33,0x55,0xaa))):
            if r['length']!=8 or any(r[k]for k in('fd','error','extended','rtr')):
                raise ValueError('Malformed compact raw feedback')
            raw[(b[0]&15,r['received_steady'])]=b
    axes={}
    for axis in (1,2,3):
        samples=[r for r in feedback if r['axis']==axis]
        times=[r['receive_time']for r in samples]
        selected=samples[max(0,bisect_right(times,lo)-1):bisect_right(times,hi)]
        if not selected or selected[0]['receive_time']>lo or selected[-1]['receive_time']<hi-.020:
            raise ValueError('Typed evidence does not cover protected edges')
        gap=0.
        for previous,current in zip(selected,selected[1:]):
            if current['feedback_count']!=previous['feedback_count']+1 or not current['receive_time']>previous['receive_time']:
                raise ValueError('Typed protected count/time gap')
            gap=max(gap,current['receive_time']-previous['receive_time'])
        if gap>=.020:
            raise ValueError('Typed protected acquisition gap exceeds20ms')
        statuses=[];maximum_delay=0.
        for r in selected:
            ns=round(r['receive_time']*1e9)
            b=next((raw[(axis,ns+d)]for d in(-1,0,1)if(axis,ns+d)in raw),None)
            if b is None:
                raise ValueError(f'Unmatched protected raw feedback axis{axis} at{ns}')
            values=dict(native_position=-12.5+(b[1]*256+b[2])*25/65535,
                velocity=-50+(b[3]*16+(b[4]>>4))*100/4095,
                torque=-10+((b[4]&15)*256+b[5])*20/4095,
                mos_temperature=b[6],rotor_temperature=b[7])
            if any(abs(values[k]-r[k])>1e-9 for k in values):
                raise ValueError('Raw/typed physical payload differs')
            statuses.append(b[0]>>4)
        axes[str(axis)]=dict(samples=len(selected),maximum_gap_s=gap,
                            all_disabled=all(x==0 for x in statuses)and all(not r['target_active']for r in selected))
    return dict(start=lo,end=hi,duration=hi-lo,axes=axes)


def audit(trial, output, roles=('parent','monitor'), require_full=False):
    trial=Path(trial)
    reports={role:json.loads((trial/('RESULT.json'if role=='parent'else'monitor-result.json')).read_text())for role in ('parent','monitor')}
    feedback=[json.loads(line)for line in(trial/'data/feedback.jsonl').open()]
    result=dict(source=ref(__file__),decoder=ref(Path(__file__).with_name('ac_raw_capture.py')),
                feedback=ref(trial/'data/feedback.jsonl'),roles={},full_interval_required=require_full,
                physical_qualification=False,scope='Independent retained raw IPC versus separately recorded typed acquisition; no physical stability qualification.')
    for role in roles:
        d=reports[role];wire,sources=observer_wire(d);o=d['proof']['off']
        if o['failure'] is not None or o['duration'] is None or o['duration']<2.:
            raise ValueError('Observer has no qualified2s disabled tail')
        tail=match_window(wire,feedback,o['tail_started'],o['tail_finished'])
        if not all(x['all_disabled']for x in tail['axes'].values()):
            raise ValueError('Raw/typed tail is not disabled')
        full=None
        if require_full:
            if not d.get('completed',d.get('success')) or d['proof']['failure'] is not None:
                raise ValueError('Online protocol incomplete')
            lo=min(d['proof']['a']['enable'],d['proof']['c']['enable_fence'])
            full=match_window(wire,feedback,lo,o['tail_finished'])
        result['roles'][role]=dict(report=ref(trial/('RESULT.json'if role=='parent'else'monitor-result.json')),
            captures=sources,tail=tail,full=full,delivered_frames=len(wire))
    result['passed']=True
    with Path(output).open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--trial',required=True);p.add_argument('--output',required=True)
    p.add_argument('--roles',nargs='+',choices=('parent','monitor'),default=['parent','monitor']);p.add_argument('--full',action='store_true')
    a=p.parse_args();r=audit(a.trial,a.output,a.roles,a.full);print(json.dumps(dict(passed=r['passed'],roles=list(r['roles']),full=a.full)))
