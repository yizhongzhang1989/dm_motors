"""Offline local observation hypothesis: play memory and a monotone curve.

This models recorded coordinate relationships, not actuator dynamics, measured
shaft truth, energy, torque, or a control compensation. No device interfaces.
"""
import math
import numpy as np


class PlayMemory:
    def __init__(self, half_width, initial_input, initial_output=None):
        if not math.isfinite(half_width) or half_width < 0:
            raise ValueError('Finite nonnegative play half-width required')
        if not math.isfinite(initial_input):
            raise ValueError('Finite initial coordinate required')
        self.half_width = float(half_width)
        self.output = float(initial_input if initial_output is None else initial_output)
        if not math.isfinite(self.output) or abs(self.output-initial_input) > half_width+1e-12:
            raise ValueError('Initial memory must lie in the play interval')

    def update(self, coordinate):
        if not math.isfinite(coordinate):
            raise ValueError('Finite coordinate required before mutation')
        self.output = min(max(self.output, coordinate-self.half_width), coordinate+self.half_width)
        return self.output


def weighted_isotonic(values, weights):
    values=np.asarray(values,dtype=float);weights=np.asarray(weights,dtype=float)
    if values.ndim!=1 or values.shape!=weights.shape or len(values)==0 or not np.all(np.isfinite(values)) or not np.all(np.isfinite(weights)) or np.any(weights<=0):
        raise ValueError('Nonempty finite values and positive weights required')
    blocks=[]
    for i,(value,weight) in enumerate(zip(values,weights)):
        blocks.append([i,i+1,float(weight),float(weight*value)])
        while len(blocks)>1 and blocks[-2][3]/blocks[-2][2] > blocks[-1][3]/blocks[-1][2]:
            right=blocks.pop();left=blocks.pop()
            blocks.append([left[0],right[1],left[2]+right[2],left[3]+right[3]])
    answer=np.empty(len(values))
    for begin,end,weight,total in blocks:answer[begin:end]=total/weight
    return answer


def fit_curve(x,y,weights,bin_width=.002):
    """Weighted binned isotonic fit, bounded by the actual training x range."""
    x=np.asarray(x,dtype=float);y=np.asarray(y,dtype=float);weights=np.asarray(weights,dtype=float)
    if x.ndim!=1 or x.shape!=y.shape or x.shape!=weights.shape or len(x)<2 or not all(np.all(np.isfinite(a))for a in(x,y,weights)) or np.any(weights<=0) or not math.isfinite(bin_width) or bin_width<=0:
        raise ValueError('Finite paired training coordinates and positive weights required')
    if np.ptp(x)<=0:raise ValueError('Training must span more than one input coordinate')
    bins=np.rint(x/bin_width).astype(np.int64);centers=[];values=[];mass=[]
    for key in np.unique(bins):
        selected=bins==key;w=weights[selected];total=float(np.sum(w))
        centers.append(float(np.dot(x[selected],w)/total));values.append(float(np.dot(y[selected],w)/total));mass.append(total)
    fitted=weighted_isotonic(values,mass)
    lo=float(np.min(x));hi=float(np.max(x))
    knots=list(centers);out=fitted.tolist()
    if knots[0]>lo:knots.insert(0,lo);out.insert(0,out[0])
    if knots[-1]<hi:knots.append(hi);out.append(out[-1])
    assert all(b>a for a,b in zip(knots,knots[1:]))
    return dict(x=knots,y=out,training_range=[lo,hi],bin_width=bin_width,
        scope='Local monotone observation fit; no extrapolation or physical coordinate calibration.')


def predict_curve(curve,x):
    x=np.asarray(x,dtype=float);lo,hi=curve['training_range']
    valid=np.isfinite(x)&(x>=lo)&(x<=hi)
    answer=np.full(x.shape,np.nan)
    answer[valid]=np.interp(x[valid],curve['x'],curve['y'])
    return answer,valid
