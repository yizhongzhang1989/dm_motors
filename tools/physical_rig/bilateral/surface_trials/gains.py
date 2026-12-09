"""Surface study settings. Send the resulting values together with SetParametersAtomically when disabled."""
import math


def parameters(stiffness, local_damping, coupling_damping):
    for name,value,lo,hi in [('stiffness',stiffness,20.,1000.),
                             ('local_damping',local_damping,.25,1.5),
                             ('coupling_damping',coupling_damping,0.,.35)]:
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not lo<=value<=hi:
            raise ValueError(f'{name} must be finite and in [{lo}, {hi}]')
    k=float(stiffness)
    hf=35. if k<=300. else 35.+15.*(k-300.)/200. if k<500. else 50.
    return dict(stiffness=k, local_damping=float(local_damping),coupling_damping=float(coupling_damping),
                spring_high_frequency_ratio=hf/k,spring_transition_time=.5+max(0.,k-500.)/500.)
