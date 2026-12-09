"""Generalize the optional B damper within the existing tunable profile.

Only parameter admission and descriptive messages change. The target law,
codec, native force limits, source timing and STOP implementation are retained.
"""
from source_priority import replace_once


def core(text):
    text=replace_once(text,
        '    coupling_mode!=CouplingMode::Bilateral || stiffness!=20. || local_damping!=.5 || coupling_damping!=.25 ||',
        '    coupling_mode!=CouplingMode::Bilateral || !std::isfinite(stiffness) || stiffness<20. || stiffness>1000. ||\n'
        '    !std::isfinite(local_damping) || local_damping<.25 || local_damping>1.5 ||\n'
        '    !std::isfinite(coupling_damping) || coupling_damping<0. || coupling_damping>.35 ||')
    return replace_once(text,
        'Extra B damping requires fixed known-free K20/B.5/D.25',
        'Extra B damping requires tunable known-free K20..1000/B.25..1.5/D0...35')


def node(text):
    text=replace_once(text,
        'Free gain40 requires known-free K20 with B native damping1.3',
        'Free gain40 requires tunable known-free with extra B native damping')
    return replace_once(text,
        '    if(settings_.research_free_slave_damping) state.message += "; slave_native_damping_extra=0.5 native_D_A=0.8 native_D_B=1.3";',
        '    if(settings_.research_free_slave_damping) state.message += "; slave_native_damping_extra=0.5 native_D_A=" +\n'
        '      std::to_string(native_gains_for_axis(settings_,0).kd) + " native_D_B=" +\n'
        '      std::to_string(native_gains_for_axis(settings_,1).kd);')
