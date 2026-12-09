"""One fixed midpoint B=.525 between tested mode14 B=.4 and B=.65.

Model only; the parent controller, all safety guards and scoring stay intact.
Only this additional mode14 parameter case is admitted.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    p = Path(source) / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(),
        'c["local_damping"].as<double>()==.65))',
        '(c["local_damping"].as<double>()==.65 || c["local_damping"].as<double>()==.525)))')
    p.chmod(0o644)
    p.write_text(s)
