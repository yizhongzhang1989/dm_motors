"""Atomic stopped settings for the isolated surface_overrun_range_hf50_v1.

Ranges are software bounds, not a physical usability qualification. Static
stiffness is K; the dynamic spring uses HF <= 50 and the original transition.
"""
import math


def parameters(stiffness, local_damping, coupling_damping):
    for name, value, low, high in (
            ('stiffness', stiffness, 20., 1000.),
            ('local_damping', local_damping, .25, 1.5),
            ('coupling_damping', coupling_damping, 0., .35)):
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or
                not math.isfinite(value) or not low <= value <= high):
            raise ValueError(f'{name} must be finite and in [{low}, {high}]')
    k = float(stiffness)
    hf = (k if k <= 35. else 35. if k <= 100. else
          35.+(k-100.)/10. if k <= 200. else
          45.+(k-200.)/60. if k <= 500. else 50.)
    return dict(stiffness=k, local_damping=float(local_damping),
                coupling_damping=float(coupling_damping),
                spring_high_frequency_ratio=hf/k,
                spring_transition_time=.5+max(0., k-500.)/500.)
