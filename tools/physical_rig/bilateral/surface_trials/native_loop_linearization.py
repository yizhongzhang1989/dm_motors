"""Finite-delay linearization of the zero-friction two-axis native loop.

This is a conditional, unsaturated small-signal model. It has no hardware I/O
and says nothing about Stribeck breakaway, gaps, saturation or finite STOPs.
The states contain position, actual motor torque and physical velocity history.
Position is sampled after each substep, native velocity has fractional delay,
motor torque follows an exponential update, and the shaft load is held over
one physics substep. Reporting filters do not enter the native servo.
"""
import math
import numpy as np


def matrix(parameters, gains, stiffness, damping, dt=1/32000):
    if len(parameters) != 2 or len(gains) != 2 or not (dt > 0):
        raise ValueError('Two axes and a positive substep required')
    layout=[]; n=0
    for p in parameters:
        if p['velocity_time_constant'] != 0:
            raise ValueError('Additional estimator filter is outside this model')
        delay=p['velocity_delay']/dt
        k=math.floor(delay); fraction=delay-k
        layout.append(dict(q=n,torque=n+1,v=n+2,steps=k,fraction=fraction))
        n+=k+4
    M=np.zeros((n,n)); B=np.zeros((n,2))
    for axis,(p,g,idx) in enumerate(zip(parameters,gains,layout)):
        q,t,v,k,f=idx['q'],idx['torque'],idx['v'],idx['steps'],idx['fraction']
        kp,kd=g; alpha=-math.expm1(-dt/p['torque_time_constant'])
        tau=np.zeros(n);tau[t]=1-alpha;tau[q]=-alpha*kp
        tau[v+k]-=alpha*kd*(1-f);tau[v+k+1]-=alpha*kd*f
        force=tau.copy()
        for other in layout:
            force[other['q']]-=stiffness
            force[other['v']]-=damping
        M[t]=tau; M[v]=dt/p['inertia']*force;M[v,v]+=1
        M[q]=.5*dt*dt/p['inertia']*force;M[q,q]+=1;M[q,v]+=dt
        for history in range(1,k+2):M[v+history,v+history-1]=1
        B[t,axis]=alpha;B[v,axis]=dt/p['inertia']*alpha
        B[q,axis]=.5*dt*dt/p['inertia']*alpha
    return M,B,layout


def spectrum(M,dt=1/32000):
    values,vectors=np.linalg.eig(M)
    residual=float(np.max(np.linalg.norm(M@vectors-vectors*values,axis=0)))
    order=np.argsort(np.abs(values))[::-1]
    leading=[]
    for i in order[:8]:
        value=values[i]
        leading.append(dict(real=float(value.real),imag=float(value.imag),
                            magnitude=float(abs(value)),
                            growth_per_s=float(math.log(abs(value))/dt),
                            frequency_hz=float(math.atan2(value.imag,value.real)/(2*math.pi*dt))))
    return dict(dimension=len(values),spectral_radius=float(max(abs(values))),
                eigenvector_residual=residual,leading=leading)
