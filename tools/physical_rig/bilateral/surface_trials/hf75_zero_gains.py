"""Atomic stopped settings for surface_hf75_zero_tunable_v1 only.

K is static small-signal rotational stiffness, Nm/rad. Instantaneous stiffness
is capped by K below35, then35 through300,50 at500 and75 at1000. These settings
are a research candidate, not an assertion of physical usability.
"""
from gains import parameters as original_parameters


def parameters(stiffness, local_damping, coupling_damping):
    result = original_parameters(stiffness, local_damping, coupling_damping)
    k = result['stiffness']
    high = min(k, 35.) if k <= 300. else (
        35.+15.*(k-300.)/200. if k < 500. else 50.+25.*(k-500.)/500.)
    result['spring_high_frequency_ratio'] = high/k
    return result
