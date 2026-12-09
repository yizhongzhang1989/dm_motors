"""Conditional sampled free-B linearization, fixed A reference.

Native delayed velocity, torque lag, returned-velocity filtering and transport,
own/peer host filters and one-cycle B actuation delay are distinct. No dry
friction, codec switching, saturation, brake, contact or hardware qualification.
"""
import math
import numpy as np
from scipy import sparse

def cycle(parameters,stiffness):
    p=parameters;h=1/32000.;layout={};n=0
    assert p['velocity_time_constant']==0 and p['feedback_velocity_source']=='physical'
    def reserve(name,count):
        nonlocal n
        v=np.arange(n,n+count);n+=count;layout[name]=v;return v
    q=reserve('position_history',65)
    v=reserve('velocity_history',math.ceil(p['velocity_delay']/h)+1)
    rf=reserve('reported_history',math.ceil(p['feedback_velocity_delay']/h)+65)
    torque,peer,own,pending,applied=reserve('scalar_states',5)
    I=np.eye(n)
    def delayed(indices,delay):
        index=delay/h;lo=math.floor(index);fraction=index-lo
        assert lo<len(indices) and (fraction==0 or lo+1<len(indices))
        return (1-fraction)*I[indices[lo]]+(fraction*I[indices[lo+1]] if fraction else 0)
    native=delayed(v,p['velocity_delay'])
    received=delayed(rf,p['feedback_velocity_delay']+.002)
    a=I.copy()
    for history in (q,v,rf):
        for j in range(1,len(history)):a[history[j]]=I[history[j-1]]
    kd=655*5/4095.
    alpha=-math.expm1(-h/p['torque_time_constant'])
    tr=(1-alpha)*I[torque]+alpha*(I[applied]-kd*native)
    a[torque]=tr
    b=p['viscous_friction'];J=p['inertia'];exponent=b*h/J
    phi1=1. if exponent==0 else -math.expm1(-exponent)/exponent
    phi2=.5+exponent*(-1/6+exponent*(1/24+exponent*(-1/120+exponent/720)))
    gv=h/J*phi1;gq=h*h/J*phi2
    a[v[0]]=math.exp(-exponent)*I[v[0]]+gv*tr
    a[q[0]]=I[q[0]]+h*phi1*I[v[0]]+gq*tr
    alpha=-math.expm1(-h/p['feedback_velocity_time_constant'])
    a[rf[0]]=(1-alpha)*I[rf[0]]+alpha*a[v[0]]
    event=I.copy();event[applied]=I[pending]
    ap=-math.expm1(-.002/.008);ao=-math.expm1(-.002/.030)
    pp=(1-ap)*I[peer]+ap*received;oo=(1-ao)*I[own]+ao*received
    event[peer]=pp;event[own]=oo
    event[pending]=-stiffness*I[q[64]]+(.25*kd/.8)*pp-.2*oo
    matrix=((sparse.csr_matrix(a)**64)@sparse.csr_matrix(event)).toarray()
    return matrix,dict(dimension=n,host_period=.002,position_age=.002,
        returned_velocity_age=.002+p['feedback_velocity_delay'],native_kd=kd,
        B_command_apply_delay=.002,own_tau=.030,peer_tau=.008)

def spectrum(matrix):
    values,vectors=np.linalg.eig(matrix)
    residual=float(np.max(np.linalg.norm(matrix@vectors-vectors*values,axis=0)))
    order=np.argsort(np.abs(values))[::-1]
    return dict(radius=float(max(abs(values))),eigenvector_residual=residual,
        leading=[dict(real=float(values[i].real),imag=float(values[i].imag),
            growth_per_s=math.log(abs(values[i]))/.002,
            frequency_hz=math.atan2(values[i].imag,values[i].real)/(2*math.pi*.002)) for i in order[:6]])
