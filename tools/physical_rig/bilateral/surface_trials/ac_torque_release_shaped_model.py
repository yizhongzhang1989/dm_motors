"""Fifth fixed candidate: staged gap take-up before final torque ramp."""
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
P_CODE,D_CODE,PEAK=328,128,108
RAMP_D_CODE=205
RAMP_INDEX,RAMP_ROWS=12575,425

def force_delta(i):
    if i<12575:return 0
    if i<12775:return math.floor(53.*(i-12575)/200.+.5)
    if i<12850:return 53
    return 53+math.floor(55.*(i-12850)/150.+.5)



def replace_once(text,before,after):
    assert text.count(before)==1,before[:100]
    return text.replace(before,after)


from ac_torque_release_model import command_bytes, review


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
        review_source=m.ref(Path(__file__).with_name('ac_torque_release_model.py')),
        profile=dict(anchor=ANCHOR,A_native_D=819,A_native_FF=2050,C_rest_P=P_CODE,C_D=D_CODE,
                     hold_seconds=25.15,torque_ramp_seconds=.85,takeup_ramp_seconds=.4,takeup_hold_seconds=.15,final_ramp_seconds=.3,takeup_ff_codes=53,C_ramp_P=0,C_ramp_D=RAMP_D_CODE,peak_ff_codes=PEAK),
        predecessor=m.ref(W/"session100-ac-torque-release-model004/RESULT.json"),
        local_screen=m.ref(W/'session100-ac-torque-local001/RESULT.json'),
        matrix='J1/J4, original/zero/Stribeck, gap phases0/-1/+1 andzero gap; fourstopcorners. Stop at first physical failure.',
        original_limits=dict(torque=.8,speed=.5,travel=.20),hardware_admission=False,
        scope='D164 linear ramp rejected at Stribeck gap breakaway peak .624524rad/s after48 physical cases passed. Use locally nonexpanding D205 and0.4s ramp to53codes,0.15s hold,0.3s ramp to108codes, preserving all bounds. This tests staged gap take-up, not a measured contact condition.'))
    shutil.copytree(OLD/'source',S)
    header=S/'single_probe_profile.hpp';s=header.read_text()
    s=replace_once(s,'inline int trajectory_direction=1;','inline int trajectory_direction=1;\ninline bool torque_ramp=false;')
    s=replace_once(s,'AC_offline_return176_loading_gain_screen_v1','AC_staged_D205_torque_ramp178_v1')
    s=replace_once(s,'inline unsigned position_code(size_t index)\n{','''inline unsigned d_code_at(size_t index)
{return torque_ramp && index>=12575 ? 205u : native_d_code;}
inline double d_request_at(size_t index)
{return (d_code_at(index)+.5)*5./4095.;}
inline unsigned p_code_at(size_t index)
{return torque_ramp && index>=12575 ? 0u : native_p_code;}
inline double p_request_at(size_t index)
{const auto code=p_code_at(index);return code==0 ? 0. : (code+.5)*500./4095.;}
inline unsigned position_code(size_t index)
{
  if(torque_ramp)return static_cast<unsigned>(anchor_code);''')
    s=replace_once(s,'inline unsigned loading_torque_code(size_t index)\n{','''inline unsigned loading_torque_code(size_t index)
{
  if(torque_ramp) {
    unsigned delta=0;
    if(index>=12575 && index<12775)delta=static_cast<unsigned>(std::floor(53.*(index-12575)/200.+.5));
    else if(index>=12775 && index<12850)delta=53;
    else if(index>=12850)delta=53+static_cast<unsigned>(std::floor(55.*(index-12850)/150.+.5));
    return 2047u+delta;
  }''')
    s=replace_once(s,'r.target.kp!=native_p_request','r.target.kp!=p_request_at(i)')
    s=replace_once(s,'r.target.kd!=native_d_request','r.target.kd!=d_request_at(i)')
    s=replace_once(s,'kp!=native_p_code||kd!=native_d_code','kp!=p_code_at(i)||kd!=d_code_at(i)')
    header.write_text(s)
    fixture=S/'native_probe_fixture.cpp';s=fixture.read_text()
    s=replace_once(s,'    if(models["ac_probe_profile"]) {','''    if(models["ac_torque_profile"]) {
      const auto p=models["ac_torque_profile"];
      if(p["name"].as<std::string>()!="hold25p15_takeup53_final108_D205_native178" ||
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
        delta=force_delta(i)
        row=dict(base,position=repr((ANCHOR+.5)*25/65535-12.5),velocity='0.0',
            kp=repr((P_CODE+.5)*500/4095 if i<RAMP_INDEX else 0.),kd=repr(((D_CODE if i<RAMP_INDEX else RAMP_D_CODE)+.5)*5/4095),torque=repr(delta*(20/4095)))
        code=mit(command_bytes(row))[0];assert code==(ANCHOR,2047,P_CODE if i<RAMP_INDEX else 0,D_CODE if i<RAMP_INDEX else RAMP_D_CODE,2047+delta)
        plan.append(row)
    plan_path=D/'C-plan.csv'
    with plan_path.open('x')as f:
        writer=csv.DictWriter(f,fieldnames=plan[0]);writer.writeheader();writer.writerows(plan)
    assert m.sha(METRIC)==METRIC_SHA
    spec=importlib.util.spec_from_file_location('fixed100metric',METRIC);metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
    geometry=m.read(W/'session98-ac-loading-gain-geometry001/RESULT.json');assert geometry['completed'] and len(geometry['rows'])==24
    rows=[];stopped=False
    ordered=sorted(geometry['rows'],key=lambda r:({'stribeck':0,'zero':1,'original':2}[r['friction']],r['factor']))
    for geometry_row in ordered:
        old=Path(geometry_row['run']['path']).parent;base=m.read(old/'models.json');base.pop('ac_probe_profile')
        base['ac_torque_profile']=dict(name='hold25p15_takeup53_final108_D205_native178',initial_a=INITIAL_A,initial_c=INITIAL_C,anchor=ANCHOR)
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
