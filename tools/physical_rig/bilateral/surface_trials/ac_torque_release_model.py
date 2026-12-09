"""Offline fixed26s hold then finite C torque ramp, retaining the stop protocol."""
import argparse
import copy
import csv
import difflib
import importlib.util
import json
import math
from pathlib import Path
import shlex
import shutil
import sys

import numpy as np
from ac_independent_actual_audit import mit
from ac_loading_raw_review import qualify_tail
from model_sidecar_archive import archive as archive_sidecar
from moving_windows import METRIC, METRIC_SHA
from trace_archive import archive_trace

ANCHOR=53519
INITIAL_A=6.2535786628723145
INITIAL_C=7.916208744049072
P_CODE,D_CODE,PEAK=328,128,92
RAMP_INDEX,RAMP_ROWS=12625,375


def replace_once(text,before,after):
    assert text.count(before)==1,before[:100]
    return text.replace(before,after)


def command_bytes(target):
    codes=[int((float(target[k])-lo)*maximum/(hi-lo)) for k,lo,hi,maximum in
           [('position',-12.5,12.5,65535),('velocity',-50,50,4095),('kp',0,500,4095),('kd',0,5,4095),('torque',-10,10,4095)]]
    p,v,k,d,t=codes
    return bytes([p>>8,p&255,v>>4,((v&15)<<4)|(k>>8),k&255,d>>4,((d&15)<<4)|(t>>8),t&255]).hex()


def review(case,summary,plan,metric):
    events=list(csv.DictReader((case/'trace.csv.events.csv').open()))
    recv=list(csv.DictReader((case/'trace.csv.rx.csv').open()))
    assert len(events)==len(recv)
    expected=[command_bytes(r) for r in plan]
    neutral='7fff7ff0000007ff';ahold='7fff7ff000333802'
    assert mit(ahold)[0]==(32767,2047,0,819,2050)
    last={};series={a:[] for a in (1,2,3)};peaks={a:0. for a in series};counts={a:{} for a in series}
    first_zero=None;fds={};plan_indices=[]
    for e,r in zip(events,recv):
        a=int(e['axis']);kind=e['kind'];sent=float(e['send_time']);app=float(e['application_time'])
        assert a==int(r['axis']) and kind==r['kind'] and e['feedback_hex']==r['feedback_hex']
        assert app==float(r['sample_time']) and float(e['feedback_delivery_time'])==float(r['delivery_time'])
        assert abs(app-sent-.001)<1e-12
        counts[a][kind]=counts[a].get(kind,0)+1
        if a==2:assert kind=='query'
        if kind in ('enable_neutral','prearm_neutral','neutral'):
            assert e['command_hex']==neutral
            if a==3 and kind=='neutral' and first_zero is None:first_zero=app
        elif kind=='arm':assert e['command_hex']==(ahold if a==1 else expected[0])
        elif kind=='mit':
            assert a==3
            i=round((sent-summary['go_time'])*500);assert 0<=i<13000
            assert abs(sent-summary['go_time']-i/500)<1e-12 and e['command_hex']==expected[i]
            plan_indices.append(i)
        elif kind=='driver_hold':assert a==3 and e['command_hex']==expected[12999]
        elif kind=='enable':assert e['command_hex']=='fffffffffffffffc' and a in (1,3)
        elif kind=='disable':
            assert e['command_hex']=='fffffffffffffffd' and a in (1,3) and a not in fds;fds[a]=app
        elif kind=='query':assert e['command_hex']==bytes((a,0,204,0,0,0,0,0)).hex()
        else:raise AssertionError(kind)
        if kind not in ('enable','disable','query'):
            assert a not in fds;last[a]=mit(e['command_hex'])[1]
        b=bytes.fromhex(r['feedback_hex']);status=b[0]>>4
        assert b[0]&15==a and status==int(r['status'])
        p=-12.5+(b[1]*256+b[2])*25/65535
        v=-50+(b[3]*16+(b[4]>>4))*100/4095
        tq=-10+((b[4]&15)*256+b[5])*20/4095
        assert all(abs(q-float(r[k]))<1e-10 for q,k in ((p,'q'),(v,'v'),(tq,'t')))
        effort=0.
        if status:
            target,vd,k,d,ff=last[a];effort=k*(target-p)+d*(vd-v)+ff
        assert abs(effort-float(r['native_estimate']))<1e-10
        peaks[a]=max(peaks[a],abs(effort))
        series[a].append([float(r['delivery_time']),p,v,tq,status])
    assert plan_indices==list(range(13000))
    assert first_zero==summary['C_zero_applied'] and fds=={3:summary['C_fd_applied'],1:summary['A_fd_applied']}
    tails={}
    for a in (1,2,3):
        series[a]=np.array(series[a]).T
        assert np.all(np.diff(series[a][0])>=0) and max(np.diff(series[a][0]))<.002000001
        assert abs(peaks[a]-summary['axes'][a-1]['native_estimate'])<1e-10
        tails[str(a)]=qualify_tail(series[a],summary['A_off_feedback'],summary['end_time'])
    assert np.all(series[2][4]==0)
    moving={};zero=summary['C_zero_applied']
    for a in (1,3):
        t,q=series[a][:2];sign=1 if a==3 else -1;spans={}
        for duration,bins in ((.02,1),(.1,4)):
            take=np.flatnonzero((t>=zero-duration)&(t<zero))
            assert len(take)>2 and t[take[0]]<=zero-duration+.005 and zero-t[take[-1]]<.005
            delta=float(sign*(q[take[-1]]-q[take[0]])/(25/65535))
            spans[str(duration)]=dict(first=float(t[take[0]]),last=float(t[take[-1]]),bins=delta,
                                      required_bins=bins,passed=bool(delta>=bins-1e-8))
        moving[str(a)]=spans
    windows=[];limits=[.5,.5,.5,.3,.4,3.]
    for name,lo in [('held',summary['go_time']+20),('Czero',zero),('Coff',summary['C_off_feedback'])]:
        grid=lo+np.arange(2500)/500
        assert all(x[0,0]<grid[0]<grid[-1]<x[0,-1] for x in series.values())
        q={a:np.interp(grid,x[0],x[1]) for a,x in series.items() if a in (1,3)}
        scores={k:metric.metric(value) for k,value in dict(A=q[1],C=q[3],relative=q[1]+q[3]).items()}
        rel=scores['relative'];values=[scores[k]['rms_3_80']*1000 for k in ('A','C','relative')]+[
            rel[k]*1000 for k in ('worst_4hz_band_rms_rad','rms_25_38','peak_to_peak')]
        windows.append(dict(name=name,begin=lo,end=lo+5,values_mrad=values,limits_mrad=limits,
                            passed=all(v<=lim for v,lim in zip(values,limits))))
    return dict(raw_feedback_matched=len(recv),native_effort_peaks=peaks,event_counts=counts,tails=tails,
        moving=moving,moving_all=all(v['passed'] for aa in moving.values() for v in aa.values()),
        windows=windows,release_windows_all=all(v['passed'] for v in windows if v['name']!='held'),
        held_window_pass=windows[0]['passed'],
        scope='Torque-input diagnostic only: no constant-speed uniformity score. Original acquired-sample moving witness and six post-release ripple gates retained.')


def main(output):
    N=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
    W=N/'resume-20261118-contact';sys.path.insert(0,str(N))
    import root_session96_C_event_enabled_support as z
    m=z.m;D=Path(output).resolve();D.mkdir();S=D/'source';OLD=W/'session98-ac-loading-gain-model001'
    native=m.read(N/'ac-position-readonly178/RESULT.json');assert native['success'] and native['fresh_ABC_disabled_after']
    assert {a:next(x['value'] for x in native['axes'][str(a)]['operations'] if x['address']==80) for a in (1,3)}=={1:INITIAL_A,3:INITIAL_C}
    assert int((INITIAL_C+12.5)*65535/25)==ANCHOR
    m.write(D/'BEFORE.json',z.fresh())
    m.write(D/'INTENT.json',dict(source=m.ref(__file__),native=m.ref(N/'ac-position-readonly178/RESULT.json'),
        profile=dict(anchor=ANCHOR,A_native_D=819,A_native_FF=2050,C_rest_P=P_CODE,C_D=D_CODE,
                     hold_seconds=25.25,torque_ramp_seconds=.75,C_ramp_P=0,peak_ff_codes=PEAK),
        matrix='J1/J4, original/zero/Stribeck, gap phases0/-1/+1 andzero gap; fourstopcorners. Stop at first physical failure.',
        original_limits=dict(torque=.8,speed=.5,travel=.20),hardware_admission=False,
        scope='First fixed torque-ramp candidate. Existing slow-uniformity failures remain; this only seeks a truly moving release.'))
    shutil.copytree(OLD/'source',S)
    header=S/'single_probe_profile.hpp';s=header.read_text()
    s=replace_once(s,'inline int trajectory_direction=1;','inline int trajectory_direction=1;\ninline bool torque_ramp=false;')
    s=replace_once(s,'AC_offline_return176_loading_gain_screen_v1','AC_hold_then_torque_ramp178_v1')
    s=replace_once(s,'inline unsigned position_code(size_t index)\n{','''inline unsigned p_code_at(size_t index)
{return torque_ramp && index>=12625 ? 0u : native_p_code;}
inline double p_request_at(size_t index)
{const auto code=p_code_at(index);return code==0 ? 0. : (code+.5)*500./4095.;}
inline unsigned position_code(size_t index)
{
  if(torque_ramp)return static_cast<unsigned>(anchor_code);''')
    s=replace_once(s,'inline unsigned loading_torque_code(size_t index)\n{','''inline unsigned loading_torque_code(size_t index)
{
  if(torque_ramp)return 2047u+(index<12625 ? 0u : static_cast<unsigned>(std::floor(92.*(index-12625)/375.+.5)));''')
    s=replace_once(s,'r.target.kp!=native_p_request','r.target.kp!=p_request_at(i)')
    s=replace_once(s,'kp!=native_p_code||kd!=native_d_code','kp!=p_code_at(i)||kd!=native_d_code')
    header.write_text(s)
    fixture=S/'native_probe_fixture.cpp';s=fixture.read_text()
    s=replace_once(s,'    if(models["ac_probe_profile"]) {','''    if(models["ac_torque_profile"]) {
      const auto p=models["ac_torque_profile"];
      if(p["name"].as<std::string>()!="hold25p25_ramp0p75_FF92_native178" ||
         p["initial_a"].as<double>()!=6.2535786628723145 || p["initial_c"].as<double>()!=7.916208744049072 ||
         p["anchor"].as<long>()!=53519)throw std::invalid_argument("Unselected torque-ramp profile");
      torque_ramp=true;initial_a=6.2535786628723145;initial_c=7.916208744049072;
      anchor_code=53519;native_p_code=328;native_d_code=128;trajectory_direction=1;
      native_p_request=(328+.5)*500./4095.;native_d_request=(128+.5)*5./4095.;
    } else if(models["ac_probe_profile"]) {''')
    fixture.write_text(s)
    for p in (header,fixture):
        old=OLD/'source'/p.name
        (D/(p.name+'.diff')).write_text(''.join(difflib.unified_diff(old.read_text().splitlines(True),p.read_text().splitlines(True),fromfile=str(old),tofile=str(p))))
    oldcl=m.read(OLD/'CLOSURE.json');assert all(m.sha(p)==h for p,h in oldcl['dependencies'].items())
    command=[v.replace(str(OLD),str(D)) for v in oldcl['command']]
    dep=m.run(['/usr/bin/timeout','60',*command[2:-3],'-MM'],m.R_ENV,D/'DEPENDENCIES.json')
    tokens=shlex.split(dep['stdout'].replace('\\\n',' '));pins={str(Path(p).resolve()):m.sha(p) for p in tokens if not p.endswith(':') and Path(p).is_file()}
    for p,h in pins.items():
        old=p.replace(str(D),str(OLD));assert old in oldcl['dependencies']
        if h!=oldcl['dependencies'][old]:assert Path(p) in (header,fixture)
    m.write(D/'CLOSURE.json',dict(command=command,dependencies=pins,parent=m.ref(OLD/'CLOSURE.json'),physical_equations_unchanged=True,source=m.ref(__file__)))
    m.run(command,m.R_ENV,D/'BUILD.json')
    parity=D/'parity';parity.mkdir();oldcase=OLD/'P328-D128-J1-original'
    run=m.run([str(D/'model'),str(oldcase/'models.json'),str(OLD/'C-return-P328-D128.csv'),str(parity/'trace.csv'),'0'],m.R_ENV,parity/'RUN.json')
    archived=m.read(oldcase/'trace.csv.archive.json');assert m.sha(parity/'trace.csv')==archived['original']['sha256']
    for suffix in ('events.csv','rx.csv'):assert m.sha(parity/('trace.csv.'+suffix))==m.sha(oldcase/('trace.csv.'+suffix))
    m.write(parity/'METRICS.json',json.loads(run['stdout']))
    m.write(parity/'RESULT.json',dict(exact_three_trace_parity=True,parent=m.ref(oldcase/'RESULT.json'),
        trace=m.ref(archive_trace(parity/'trace.csv',parity/'RUN.json')),
        sidecars=[m.ref(archive_sidecar(parity/name,parity/'RUN.json')) for name in ('trace.csv.events.csv','trace.csv.rx.csv')]))
    base_rows=list(csv.DictReader((OLD/'C-return-P328-D128.csv').open()));plan=[]
    for i,base in enumerate(base_rows):
        delta=0 if i<RAMP_INDEX else math.floor(PEAK*(i-RAMP_INDEX)/RAMP_ROWS+.5)
        row=dict(base,position=repr((ANCHOR+.5)*25/65535-12.5),velocity='0.0',
            kp=repr((P_CODE+.5)*500/4095 if i<RAMP_INDEX else 0.),kd=repr((D_CODE+.5)*5/4095),torque=repr(delta*(20/4095)))
        code=mit(command_bytes(row))[0];assert code==(ANCHOR,2047,P_CODE if i<RAMP_INDEX else 0,D_CODE,2047+delta)
        plan.append(row)
    plan_path=D/'C-plan.csv'
    with plan_path.open('x')as f:
        writer=csv.DictWriter(f,fieldnames=plan[0]);writer.writeheader();writer.writerows(plan)
    assert m.sha(METRIC)==METRIC_SHA
    spec=importlib.util.spec_from_file_location('fixed100metric',METRIC);metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
    geometry=m.read(W/'session98-ac-loading-gain-geometry001/RESULT.json');assert geometry['completed'] and len(geometry['rows'])==24
    rows=[];stopped=False
    for geometry_row in geometry['rows']:
        old=Path(geometry_row['run']['path']).parent;base=m.read(old/'models.json');base.pop('ac_probe_profile')
        base['ac_torque_profile']=dict(name='hold25p25_ramp0p75_FF92_native178',initial_a=INITIAL_A,initial_c=INITIAL_C,anchor=ANCHOR)
        for timing in ('0','latezero','latefd','lateboth'):
            assert all(m.sha(p)==h for p,h in pins.items()) and shutil.disk_usage(D).free>500_000_000
            case=D/(old.name.replace('P328-D128-','')+'--'+timing);case.mkdir();m.write(case/'models.json',base)
            try:receipt=m.run([str(D/'model'),str(case/'models.json'),str(plan_path),str(case/'trace.csv'),timing],m.R_ENV,case/'RUN.json')
            except RuntimeError:receipt=m.read(case/'RUN.json')
            row=dict(factor=geometry_row['factor'],friction=geometry_row['friction'],gap=geometry_row['gap'],phase=geometry_row['phase'],timing=timing,
                run=m.ref(case/'RUN.json'),returncode=receipt['returncode'],hardware_admission=False)
            if receipt['returncode'] in (0,2):
                summary=json.loads(receipt['stdout']);assert summary['completed'] and summary['B_always_disabled']
                m.write(case/'METRICS.json',summary);row['metrics']=m.ref(case/'METRICS.json');row['guards_passed']=summary['guards_passed']
                row['review']=review(case,summary,plan,metric)
            row['trace']=m.ref(archive_trace(case/'trace.csv',case/'RUN.json'))
            if receipt['returncode'] in (0,2):row['sidecars']=[m.ref(archive_sidecar(case/name,case/'RUN.json')) for name in ('trace.csv.events.csv','trace.csv.rx.csv')]
            m.write(case/'RESULT.json',row);rows.append(row)
            print(json.dumps(dict(case=case.name,guards=row.get('guards_passed'),moving=row.get('review',{}).get('moving_all'),
                release=row.get('review',{}).get('release_windows_all'))),flush=True)
            if not row.get('guards_passed',False):stopped=True;break
        if stopped:break
    m.write(D/'RESULT.json',dict(completed=not stopped and len(rows)==96,rows=rows,source=m.ref(__file__),binary=m.ref(D/'model'),
        closure=m.ref(D/'CLOSURE.json'),plan=m.ref(plan_path),native=m.ref(N/'ac-position-readonly178/RESULT.json'),metric=m.ref(METRIC),
        parity=m.ref(parity/'RESULT.json'),physical_failure=stopped,hardware_admission=False,after=z.fresh(),
        scope='Exact fixed torque-ramp finite models and raw/ripple/moving review only. No new hardware input admitted; original low-speed failures unchanged.'))
    return 2 if stopped else 0


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--output',required=True)
    raise SystemExit(main(ap.parse_args().output))
