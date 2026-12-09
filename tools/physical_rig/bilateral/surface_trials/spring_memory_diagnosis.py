"""Read-only spring reconstruction and controller-coordinate loop diagnostics.

These are requested torques versus accepted controller positions, not measured
shaft work. The ideal impedance calculation omits all device/report delays.
"""
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.signal import welch
from slave_progress_replay import ref


def checked(reference):
    assert ref(reference['path'])==reference
    return Path(reference['path'])


def analyze(replay_receipt):
    replay_receipt=Path(replay_receipt)
    r=json.loads(replay_receipt.read_text())
    assert r['passed'] and r['actual_encoded_mismatches']==0
    assert (r['K'],r['HF'],r['tau'],r['B'],r['D'])==(500,50,.5,.65,.3)
    data=checked(r['input']);output=checked(r['output'])
    origin=np.fromstring(data.open().readline(),sep=' ')
    inputs=np.loadtxt(data,skiprows=1);targets=np.loadtxt(output)
    assert inputs.shape[1]==9 and targets.shape==(len(inputs),11)
    assert np.array_equal(inputs[:,0],targets[:,0])
    assert len(inputs)>15000 and np.all(np.diff(inputs[:,0])>=0)
    t=inputs[:,0];e=(inputs[:,7]-origin[0])-(inputs[:,8]-origin[1])
    slow=np.zeros(len(t));u=np.zeros(len(t));previous=0.;filtered=0.;last=t[0]
    for i in range(1,len(t)):
        dt=t[i]-last;assert 0<=dt<=.020+1e-12
        if dt>0:
            a=dt/(2*r['tau']);filtered=((1-a)*filtered+a*(e[i]+previous))/(1+a)
            previous=e[i];last=t[i];u[i]=r['HF']*e[i]+(r['K']-r['HF'])*filtered
        else:u[i]=u[i-1]
        slow[i]=filtered
    spring=-.64*np.tanh(u/.64)
    # The target table was verified against the actual binary and emitted
    # targets. Undo only the existing native velocity-code compensation.
    kd=778*5/4095.;reconstruction=[]
    for axis,offset in ((1,1),(2,6)):
        velocity=targets[:,offset];ff=targets[:,offset+1]
        vc=targets[:,offset+3];vd=-50.+vc*100/4095.
        force=ff-kd*(velocity-vd)
        error=float(np.max(np.abs(force-spring*(1 if axis==1 else -1))))
        assert error<1e-9;reconstruction.append(error)
    # A documented algebraic comparison, not two independently actuated paths:
    # conservative instantaneous HF spring plus the remaining memory request.
    instantaneous=-.64*np.tanh(r['HF']*e/.64)
    instantaneous[0]=0.
    memory=spring-instantaneous
    actual_path=checked(r['source_files']['result.json']);actual=json.loads(actual_path.read_text())
    assert actual['execution_complete'] and actual['failure'] is None
    start=actual['start'];relative=t-start
    rows=[]
    for begin in (3.,12.,21.):
        # Include exact window boundaries by interpolation, never extend data.
        a=start+begin;b=a+5.;assert t[0]<a<b<t[-1]
        use=(t>a)&(t<b);tw=np.r_[a,t[use],b]
        ew=np.interp(tw,t,e);parts={}
        for name,force in (('total_spring',spring),('instantaneous_HF_comparison',instantaneous),('memory_remainder',memory)):
            work=[]
            for shift in (-.004,0.,.004):
                fw=np.interp(tw+shift,t,force)
                increments=.5*(fw[1:]+fw[:-1])*np.diff(ew)
                work.append(dict(force_time_shift_s=shift,net_mJ=float(np.sum(increments)*1000),
                    positive_mJ=float(np.sum(np.maximum(increments,0))*1000),negative_mJ=float(np.sum(np.minimum(increments,0))*1000)))
            parts[name]=work
        freq_time=a+np.arange(2500)/500.;eq=np.interp(freq_time,t,e)
        freq,power=welch(eq,fs=500.,nperseg=1000,noverlap=500,detrend='linear')
        band=(freq>=3)&(freq<=80);peak=float(freq[band][np.argmax(power[band])])
        fw=np.interp(tw,t,spring);dtw=np.diff(tw)
        resolved=np.abs(ew[:-1])>25/65535.
        # A request sharing the sign of nonzero relative error pushes it further
        # at that accepted coordinate. It is not a torque-at-shaft statement.
        nonrestoring=resolved&(fw[:-1]*ew[:-1]>0)
        potential=lambda q:.64**2/r['HF']*(np.logaddexp(r['HF']*q/.64,-r['HF']*q/.64)-np.log(2.))
        du=float(potential(ew[-1])-potential(ew[0]))
        exact_hf_work=-du*1000.
        rows.append(dict(begin_s=begin,end_s=begin+5,relative_peak_hz_3_80=peak,
            relative_peak_to_peak_mrad=float(np.ptp(ew)*1000),controller_coordinate_work=parts,
            exact_HF_potential_work_mJ=exact_hf_work,
            HF_trapezoid_minus_potential_mJ=parts['instantaneous_HF_comparison'][1]['net_mJ']-exact_hf_work,
            resolved_error_time_s=float(np.sum(dtw[resolved])),nonrestoring_request_time_s=float(np.sum(dtw[nonrestoring]))))
    return dict(passed=True,rows=rows,samples=len(t),spring_reconstruction_errors=reconstruction,
        replay=ref(replay_receipt),input=ref(data),output=ref(output),actual=ref(actual_path),script=ref(__file__),
        scope='Exact saved spring requests reconstructed. Work uses synchronized controller coordinates and requested torques; shifted-force sensitivity is descriptive, not measured shaft work, a causal motor test or physical passivity proof. HF comparison plus memory remainder is a declared nonlinear algebraic split. No performance threshold or qualification changed.'),np.column_stack((relative,t,e,slow,spring,instantaneous,memory))


def ideal_impedance():
    rows=[]
    for k in (20.,50.,100.,200.,500.,1000.):
        hf=35. if k<=300 else (35.+(k-300)*15./200. if k<500 else 50.)
        tau=.5+max(0.,k-500)/500.;differential_damping=.65/2+.3
        for f in (1.,3.,4.,4.5,5.,6.,10.,20.,50.):
            omega=2*math.pi*f;s=1j*omega
            impedance=(hf+(k-hf)/(1+tau*s))/s
            formula=-(k-hf)*tau/(1+(omega*tau)**2)
            assert abs(impedance.real-formula)<1e-12
            # Independent periodic integral, not the discrete controller model.
            ts=np.arange(40001)/(4000*f);q=np.sin(omega*ts)*1e-5
            stiffness=hf+(k-hf)/(1+tau*s)
            force=-np.imag(stiffness*np.exp(1j*omega*ts))*1e-5
            work=np.sum(.5*(force[1:]+force[:-1])*np.diff(q))/10
            theory=-formula*(1e-5*omega)**2/(2*f)
            assert abs(work-theory)<max(1e-15,abs(theory)*5e-7)
            rows.append(dict(K=k,HF=hf,tau=tau,frequency_hz=f,spring_real_impedance=formula,
                ideal_native_differential_damping=differential_damping,
                ideal_combined_real_impedance=formula+differential_damping,
                sinusoid_spring_output_work_J_per_cycle=float(work),analytical_output_work_J_per_cycle=theory))
    return dict(passed=True,rows=rows,script=ref(__file__),
        scope='Ideal unsaturated continuous transfer with instantaneous velocities and no sampling/transport/device effects. Zspring=[HF+(K-HF)/(1+tau*s)]/s; its real part is negative for K>HF. Pair relative-coordinate damping is B/2+D=.625. Negative ideal real part is a mechanism warning, not proof of actual closed-loop instability or permission to increase native damping.')


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('replay',type=Path);p.add_argument('directory',type=Path)
    args=p.parse_args();args.directory.mkdir()
    result,trace=analyze(args.replay)
    target=args.directory/'spring-trace.csv'
    with target.open('x')as h:
        writer=csv.writer(h);writer.writerow(('relative_time','common_time','relative_position','slow_position','spring_request_A','instantaneous_HF_comparison_A','memory_remainder_A'));writer.writerows(trace)
    result['trace']=ref(target)
    with(args.directory/'RESULT.json').open('x')as h:json.dump(result,h,indent=2,allow_nan=False)
    with(args.directory/'IDEAL-IMPEDANCE.json').open('x')as h:json.dump(ideal_impedance(),h,indent=2,allow_nan=False)
    print(json.dumps(dict(samples=result['samples'],errors=result['spring_reconstruction_errors'],rows=result['rows']),indent=2))
