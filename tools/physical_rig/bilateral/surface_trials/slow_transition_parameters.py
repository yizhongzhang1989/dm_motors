"""Atomic settings for the isolated slow-transition research profile only."""
from gains import parameters as original_parameters


def parameters(stiffness, local_damping, coupling_damping):
    selected = original_parameters(stiffness, local_damping, coupling_damping)
    k = selected['stiffness']
    selected['spring_transition_time'] = (.5 if k <= 300 else
        .5+(k-300)/400 if k < 500 else 1.+(k-500)/1000)
    return selected
