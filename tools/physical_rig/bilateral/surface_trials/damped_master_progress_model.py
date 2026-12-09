"""One fixed model23 contrast: local damping1.0 instead of0.65.

All controller code, finite assistance history and physical gates remain exact.
The new value is admitted only for mode23; no runtime node is changed here.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    path=Path(source)/'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    text=replace_once(path.read_text(),
        'c["local_damping"].as<double>()==.65)) && c["coupling_damping"].as<double>()==.3 &&',
        '(c["local_damping"].as<double>()==.65 || (c["progress_assist_mode"].as<int>()==23 && '
        'c["local_damping"].as<double>()==1.)))) && c["coupling_damping"].as<double>()==.3 &&')
    text=replace_once(text,
        'require(c["local_damping"].as<double>()==.65,"Master motion mode requires B=.65");',
        'require(c["local_damping"].as<double>()==.65 || c["local_damping"].as<double>()==1.,'
        '"Master progress mode requires explicitly selected B=.65 or B=1");')
    path.chmod(0o644);path.write_text(text)
