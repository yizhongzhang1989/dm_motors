"""Offline raw review with closed two-second tail coverage on exact model ticks.

The nominal phase98 review is preserved. Its provisional moving-release field
still requires ac_loading_gain_review's acquired-sample performance review.
"""
import csv
import numpy as np
from ac_independent_actual_audit import mit
from motion_uniformity import measure


def qualify_tail(series, begin, end):
    ticks=np.rint(series[0]*32000).astype(np.int64)
    assert np.max(abs(series[0]*32000-ticks))<1e-6
    lo,hi=round(begin*32000),round(end*32000)
    assert hi-lo==64000 and np.all(np.diff(ticks)>=0)
    first=int(np.searchsorted(ticks,lo,side='right'))-1
    last=int(np.searchsorted(ticks,hi,side='left'))
    assert 0<=first<last<len(ticks)
    selected=ticks[first:last+1]
    assert selected[0]<=lo and selected[-1]>=hi
    assert max(np.diff(selected))<=64
    assert np.all(series[4,first:last+1]==0)
    return dict(begin_tick=lo,end_tick=hi,first_tick=int(selected[0]),last_tick=int(selected[-1]),samples=len(selected))


def review(folder, summary, pc, dc):
    """Independent packet-level native effort plus unchanged motion windows."""
    events=list(csv.DictReader((folder/'trace.csv.events.csv').open()))
    recv=list(csv.DictReader((folder/'trace.csv.rx.csv').open()))
    assert len(events)==len(recv)
    last={};series={a:[] for a in (1,2,3)};peaks={a:0. for a in series}
    for e,r in zip(events,recv):
        a=int(e['axis']);assert a==int(r['axis'])
        assert e['feedback_hex']==r['feedback_hex'] and e['kind']==r['kind']
        assert float(e['application_time'])==float(r['sample_time'])
        assert float(e['feedback_delivery_time'])==float(r['delivery_time'])
        if e['kind'] not in ('enable','disable','query'):
            codes,command=mit(e['command_hex']);last[a]=command
            if e['kind'] in ('arm','mit'):
                assert codes[2:4]==((0,819) if a==1 else (pc,dc))
        b=bytes.fromhex(r['feedback_hex']);status=b[0]>>4
        assert b[0]&15==a and status==int(r['status'])
        p=-12.5+(b[1]*256+b[2])*25/65535
        v=-50+(b[3]*16+(b[4]>>4))*100/4095
        tq=-10+((b[4]&15)*256+b[5])*20/4095
        assert all(abs(q-float(r[k]))<1e-10 for q,k in ((p,'q'),(v,'v'),(tq,'t')))
        estimate=0.
        if status:
            target,vd,k,d,ff=last[a];estimate=k*(target-p)+d*(vd-v)+ff
        assert abs(estimate-float(r['native_estimate']))<1e-10
        peaks[a]=max(peaks[a],abs(estimate))
        series[a].append([float(r['delivery_time']),p,v,tq,status])
    uniform,release={},{}
    for a in (1,2,3):
        series[a]=np.array(series[a]).T
        assert max(np.diff(series[a][0]))<.002000001
        assert abs(peaks[a]-summary['axes'][a-1]['native_estimate'])<1e-10
        qualify_tail(series[a], summary['A_off_feedback'], summary['end_time'])
    assert np.all(series[2][4]==0)
    for lo,sign in ((3,-1),(12,1),(21,-1)):
        grid=summary['go_time']+lo+np.arange(2500)*.002
        uniform[str(lo)]={}
        for a in (1,3):
            x=series[a]
            uniform[str(lo)][str(a)]=measure(np.interp(grid,x[0],x[1]),sample_period=.002,
                                           expected_rate=(sign if a==3 else -sign)*.02)
    zero=summary['C_zero_applied']
    for a in (1,3):
        t,q=series[a][:2];sign=-1 if a==3 else 1
        hit=np.flatnonzero(t<zero)
        end=hit[-1]
        bins={str(span):float(sign*(q[end]-np.interp(zero-span,t,q))/(25/65535)) for span in (.02,.1)}
        release[str(a)]=dict(bins=bins,passed=bins['0.02']>=1-1e-8 and bins['0.1']>=4-1e-8)
    return dict(raw_feedback_matched=len(recv),native_effort_peaks=peaks,uniformity=uniform,
        uniform_fractions={k:{a:v['uniform_fraction'] for a,v in vv.items()} for k,vv in uniform.items()},
        moving_release=release,all_uniform=all(v['passed'] for vv in uniform.values() for v in vv.values()),
        all_moving=all(v['passed'] for v in release.values()),
        scope='Original uniformity and pre-zero displacement requirements; release oscillation windows not yet scored.')
