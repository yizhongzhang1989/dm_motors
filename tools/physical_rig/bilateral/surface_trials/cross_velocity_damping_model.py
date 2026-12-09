"""One fixed mode14 B=.65/D=.3 contrast on the copied B=.4/D=.3 fixture.

Native damping .95 stays below the original shared-path setting of1.0.
Only this additional case is admitted. No control law, guard or ROS changes.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    p = Path(source) / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(),
        'c["local_damping"].as<double>()==.4 && c["coupling_damping"].as<double>()==.3 &&',
        '(c["local_damping"].as<double>()==.4 || (c["progress_assist_mode"].as<int>()==14 &&\n'
        '       c["local_damping"].as<double>()==.65)) && c["coupling_damping"].as<double>()==.3 &&')
    p.chmod(0o644)
    p.write_text(s)
