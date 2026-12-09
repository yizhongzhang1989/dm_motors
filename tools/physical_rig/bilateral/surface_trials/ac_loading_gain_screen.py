"""Finite offline A/C loading sensitivity, with exact codec and lifecycle.

This program has no hardware admission path. It imports the current read-only
support solely to pin dependencies, launch offline children and verify disabled
hardware before/after. New plans are deliberately incompatible with the old
524-bin translation admission.
"""
import argparse
import ast
import copy
import csv
import difflib
import gzip
import json
import math
from pathlib import Path
import shlex
import shutil
import sys

import numpy as np
from scipy.linalg import eig

from ac_independent_actual_audit import mit
from motion_uniformity import measure
from trace_archive import archive_trace


def replace_once(text, old, new):
    assert text.count(old) == 1, old[:100]
    return text.replace(old, new)


def main(output):
    N = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
    W = N/'resume-20261118-contact';sys.path.insert(0,str(N))
    import root_session96_C_event_enabled_support as z
    m = z.m
    D = Path(output).resolve();D.mkdir();S = D/'source'
    OLD = W/'session91-ac-stop-timing-model003'
    model_parent = W/'session90-ac-local-damping-model001/J1-original-original-phase0/models.json'
    old_plan = W/'session90-ac-local-damping-model001/C-plan.csv'
    native_path = N/'ac-position-readonly176/RESULT.json'
    native = m.read(native_path)
    assert native['success'] and native['fresh_ABC_disabled_after']
    initial = {a:next(x['value'] for x in native['axes'][str(a)]['operations'] if x['address']==80)
               for a in (1,3)}
    assert initial == {1:6.11704683303833,3:8.0660400390625}
    anchor = int((initial[3]+12.5)*65535/25)
    assert anchor == 53911
    m.write(D/'BEFORE.json',z.fresh())
    shutil.copytree(OLD/'source',S)
    header = S/'single_probe_profile.hpp';s=header.read_text()
    s=replace_once(s,'constexpr unsigned native_d_code = 164, rest_ff_code = 2047;',
        'inline unsigned native_d_code=164, native_p_code=164; constexpr unsigned rest_ff_code=2047;\ninline int trajectory_direction=1;')
    s=replace_once(s,'constexpr double native_d_request = (native_d_code + .5) * 5. / 4095.;',
        'inline double native_d_request = (native_d_code + .5) * 5. / 4095.;')
    s=replace_once(s,'constexpr double initial_a=6.458153247833252, initial_c=7.725595951080322;',
        'inline double initial_a=6.458153247833252, initial_c=7.725595951080322;')
    s=replace_once(s,'constexpr long anchor_code=53019;','inline long anchor_code=53019;')
    s=replace_once(s,'constexpr double native_p_request=(164+.5)*500./4095.;',
        'inline double native_p_request=(164+.5)*500./4095.;')
    s=replace_once(s,'anchor_code+std::llround(q/(25./65535.))',
        'anchor_code+trajectory_direction*std::llround(q/(25./65535.))')
    s=replace_once(s,'2047+static_cast<long>(std::floor(61.*rate+.5))',
        '2047+trajectory_direction*static_cast<long>(std::floor(61.*rate+.5))')
    s=replace_once(s,'kp!=164||kd!=164','kp!=native_p_code||kd!=native_d_code')
    s=replace_once(s,'AC_localA_D819_FF2050_C_P164_D164_FF61_native167_v1',
        'AC_offline_return176_loading_gain_screen_v1')
    header.write_text(s)
    fixture=S/'native_probe_fixture.cpp';s=fixture.read_text()
    s=replace_once(s,'    const auto models = YAML::LoadFile(argv[1]);', '''    const auto models = YAML::LoadFile(argv[1]);
    if(models["ac_probe_profile"]) {
      const auto p=models["ac_probe_profile"];
      initial_a=p["initial_a"].as<double>(); initial_c=p["initial_c"].as<double>();
      anchor_code=p["anchor"].as<long>(); trajectory_direction=p["direction"].as<int>();
      native_p_code=p["P_code"].as<unsigned>(); native_d_code=p["D_code"].as<unsigned>();
      if(initial_a!=6.11704683303833 || initial_c!=8.0660400390625 || anchor_code!=53911 ||
         trajectory_direction!=-1 || !((native_p_code==164&&native_d_code==164)||
         (native_p_code==246&&native_d_code==128)||(native_p_code==328&&native_d_code==128)))
        throw std::invalid_argument("Unselected offline return profile");
      native_p_request=(native_p_code+.5)*500./4095.;
      native_d_request=(native_d_code+.5)*5./4095.;
    }''')
    s=replace_once(s,'    if ((!inertia_one && !inertia_four) || (!zero_friction && !original_friction) ||\n      a.friction_model != "coulomb_viscous" || c.friction_model != "coulomb_viscous" ||',
        '''    const bool added_stribeck = a.coulomb_friction==.1470528020277679 &&
      a.viscous_friction==.009665463671690223 && a.static_friction==.23 &&
      c.coulomb_friction==.10958108069236736 && c.viscous_friction==.017122812763445072 &&
      c.static_friction==.23 && a.friction_model=="stribeck" && c.friction_model=="stribeck" &&
      a.stribeck_velocity==.015 && c.stribeck_velocity==.015;
    const bool selected_friction=added_stribeck || ((zero_friction||original_friction)&&
      a.friction_model=="coulomb_viscous"&&c.friction_model=="coulomb_viscous");
    if ((!inertia_one && !inertia_four) || !selected_friction ||''')
    fixture.write_text(s)
    for path in (header,fixture):
        old=OLD/'source'/path.name
        (D/(path.name+'.diff')).write_text(''.join(difflib.unified_diff(
            old.read_text().splitlines(True),path.read_text().splitlines(True),fromfile=str(old),tofile=str(path))))
    oldcl=m.read(OLD/'model-CLOSURE.json')
    assert all(m.sha(p)==h for p,h in oldcl['dependencies'].items())
    cmd=[v.replace(str(OLD),str(D)) for v in oldcl['command']]
    dep=m.run(['/usr/bin/timeout','60',*cmd[2:-3],'-MM'],m.R_ENV,D/'DEPENDENCIES.json')
    tokens=shlex.split(dep['stdout'].replace('\\\n',' '))
    pins={str(Path(p).resolve()):m.sha(p) for p in tokens if not p.endswith(':') and Path(p).is_file()}
    for p,h in pins.items():
        original=p.replace(str(D),str(OLD))
        assert original in oldcl['dependencies']
        if h!=oldcl['dependencies'][original]:assert Path(p) in (header,fixture)
    m.write(D/'CLOSURE.json',dict(command=cmd,dependencies=pins,parent=m.ref(OLD/'model-CLOSURE.json'),
        physical_equations_unchanged=True,source=m.ref(__file__)))
    m.run(cmd,m.R_ENV,D/'BUILD.json')
    # Byte-for-byte parity on the existing late-zero case, including sampled
    # command accounting fixed in phase91. Only the JSON profile label differs.
    parity=D/'parity';parity.mkdir()
    m.run([str(D/'model'),str(model_parent),str(old_plan),str(parity/'trace.csv'),'latezero'],m.R_ENV,parity/'RUN.json')
    prior=OLD/'latezero--J1-original-original-phase0'
    archived=m.read(prior/'trace.csv.archive.json')
    assert m.sha(parity/'trace.csv')==archived['original']['sha256']
    for suffix in ('events.csv','rx.csv'):
        assert m.sha(parity/('trace.csv.'+suffix))==m.sha(prior/('trace.csv.'+suffix))
    m.write(parity/'RESULT.json',dict(exact_three_trace_parity=True,parent=m.ref(prior/'RESULT.json'),
        archive=m.ref(archive_trace(parity/'trace.csv',parity/'RUN.json'))))
    # Save the local matrix source and all screened pairs, including rejections.
    old_local=W/'session90_ac_local.py'
    f=next(n for n in ast.parse(old_local.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='matrix')
    baseline=m.read(model_parent)
    a,c=[dict(baseline['defaults']['parameters'],**baseline['motors'][f'motor_{i}']['parameters']) for i in (1,3)]
    namespace=dict(np=np,math=math,a=a,c=c,link=baseline['couplings']['ac'],Da=1.)
    exec(compile(ast.Module(body=[f],type_ignores=[]),str(old_local),'exec'),namespace)
    local=[]
    for pc,dc in ((164,164),(246,128),(328,100),(328,128),(328,164),(656,164),(656,256)):
        namespace.update(Pc=pc*500/4095,Dc=dc*5/4095)
        for factor in (1,4):
            for hz in (32000,64000):
                for engaged in (False,True):
                    matrix=namespace['matrix'](factor,hz,True,True,engaged)
                    values,vectors=eig(matrix)
                    residual=max(float(np.linalg.norm(matrix@vectors[:,i]-v*vectors[:,i],np.inf)/
                        ((np.linalg.norm(matrix,np.inf)+abs(v))*np.linalg.norm(vectors[:,i],np.inf))) for i,v in enumerate(values))
                    assert residual<1e-8
                    selected=values[abs(values-1)>1e-8]
                    ix=int(np.argmax(abs(selected)));value=selected[ix]
                    local.append(dict(P_code=pc,D_code=dc,factor=factor,hz=hz,engaged=engaged,
                        growth=math.log(abs(value))*hz,frequency=abs(float(np.angle(value)*hz/(2*np.pi))),residual=residual))
    m.write(D/'LOCAL.json',dict(rows=local,parent=m.ref(old_local),source=m.ref(__file__),
        hardware_admission=False,scope='Zero-friction homogeneous smooth branches only, with native velocity delay. No nonlinear or stability qualification.'))
    base_rows=list(csv.DictReader(old_plan.open()));plan_refs={}
    profiles=((164,164),(246,128),(328,128))
    for pc,dc in profiles:
        assert all(r['growth']<0 for r in local if (r['P_code'],r['D_code'])==(pc,dc))
        plan=D/f'C-return-P{pc}-D{dc}.csv'
        with plan.open('x') as out:
            writer=csv.DictWriter(out,fieldnames=base_rows[0].keys());writer.writeheader()
            for r in base_rows:
                old_code=int((float(r['position'])+12.5)*65535/25)
                new_code=anchor-(old_code-53019)
                new=dict(r,position=repr((new_code+.5)*25/65535-12.5),
                         kp=repr((pc+.5)*500/4095),kd=repr((dc+.5)*5/4095),
                         torque=repr(-float(r['torque'])))
                assert int((float(new['position'])+12.5)*65535/25)==new_code
                writer.writerow(new)
        plan_refs[f'P{pc}-D{dc}']=m.ref(plan)
    m.write(D/'SELECTION.json',dict(native=m.ref(native_path),initial=initial,anchor=anchor,direction=-1,
        plans=plan_refs,source=m.ref(__file__),local=m.ref(D/'LOCAL.json'),
        parameters='A D819/FF2050 unchanged. C P164/D164 baseline, P246/D128 and P328/D128; all FF61, velocity zero, mirrored 26s path. First zero/100ms/FD/A five seconds/all-off two seconds unchanged.',
        friction_scope='Fs=.23 per axis and Stribeck speed .015 are sensitivity assumptions motivated by AC007; not fitted or calibrated parameters.',
        cases='Each profile: J1/J4, original/zero/Stribeck, original gap phase0. Incomplete phase/zero-gap/stop-timing coverage cannot grant hardware admission.',
        hardware_admission=False))
    summaries=[]
    for pc,dc in profiles:
        for factor in (1,4):
            for friction in ('original','stribeck','zero'):
                assert all(m.sha(p)==h for p,h in pins.items())
                assert shutil.disk_usage(D).free>700_000_000
                P=D/f'P{pc}-D{dc}-J{factor}-{friction}';P.mkdir()
                model=copy.deepcopy(baseline)
                model['ac_probe_profile']=dict(initial_a=initial[1],initial_c=initial[3],anchor=anchor,
                                               direction=-1,P_code=pc,D_code=dc)
                for axis in (1,3):
                    pars=model['motors'][f'motor_{axis}']['parameters']
                    pars['inertia']*=factor
                    if friction=='zero':
                        for k in ('static_friction','coulomb_friction','viscous_friction'):pars[k]=0.
                    if friction=='stribeck':
                        pars.update(static_friction=.23,friction_model='stribeck',stribeck_velocity=.015)
                    model['motors'][f'motor_{axis}']['evidence']['return176_sensitivity']=dict(
                        status='assumed',parameters=['inertia','static_friction','coulomb_friction','viscous_friction','friction_model','stribeck_velocity'],
                        source=str(Path(__file__).resolve()),note='Offline sensitivity only; no low-speed friction identification.')
                m.write(P/'models.json',model)
                command=[str(D/'model'),str(P/'models.json'),plan_refs[f'P{pc}-D{dc}']['path'],str(P/'trace.csv'),'0']
                try:r=m.run(command,m.R_ENV,P/'RUN.json')
                except RuntimeError:r=m.read(P/'RUN.json')
                row=dict(profile=[pc,dc],factor=factor,friction=friction,run=m.ref(P/'RUN.json'),
                         returncode=r['returncode'],hardware_admission=False)
                if r['returncode'] in (0,2):
                    value=json.loads(r['stdout']);assert value['completed'] and value['B_always_disabled']
                    m.write(P/'METRICS.json',value);row['metrics']=m.ref(P/'METRICS.json')
                    row['guards_passed']=value['guards_passed']
                    row['motion']=review(P,value,pc,dc)
                row['archive']=m.ref(archive_trace(P/'trace.csv',P/'RUN.json'))
                m.write(P/'RESULT.json',row);summaries.append(row)
                print(json.dumps(dict(case=P.name,returncode=r['returncode'],guards=row.get('guards_passed'),
                    uniform=row.get('motion',{}).get('uniform_fractions'))),flush=True)
                if r['returncode'] not in (0,2):raise RuntimeError('Model numerical/input failure; no later cases')
    m.write(D/'RESULT.json',dict(completed=True,rows=summaries,selection=m.ref(D/'SELECTION.json'),
        closure=m.ref(D/'CLOSURE.json'),binary=m.ref(D/'model'),parity=m.ref(parity/'RESULT.json'),
        hardware_admission=False,after=z.fresh(),source=m.ref(__file__)))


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
        tail=series[a][:,series[a][0]>=summary['A_off_feedback']-1e-12]
        assert tail[0,-1]-tail[0,0]>=2.-1e-12 and np.all(tail[4]==0)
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


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--output',required=True)
    main(ap.parse_args().output)
