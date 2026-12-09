"""Admit one offline D=0 contrast in the already implemented mode14 core.

Local B=.65 is retained. Removing D=.3 removes peer velocity feedforward and
the corresponding native damping increment: native KD=.95 becomes .65.
Ideal common-mode damping is unchanged, differential damping is reduced.
No controller math, loading input, production source, or guard is modified.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    p = Path(source) / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    old = 'c["local_damping"].as<double>()==.65)) && c["coupling_damping"].as<double>()==.3 &&'
    new = ('c["local_damping"].as<double>()==.65)) &&\n'
           '      (c["coupling_damping"].as<double>()==.3 ||\n'
           '       (c["progress_assist_mode"].as<int>()==14 &&\n'
           '        c["local_damping"].as<double>()==.65 &&\n'
           '        c["coupling_damping"].as<double>()==0.)) &&')
    text = replace_once(p.read_text(), old, new)
    p.chmod(0o644)
    p.write_text(text)
