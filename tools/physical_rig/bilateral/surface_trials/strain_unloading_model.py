"""One fixed linear stored-strain unloading branch, replacing selected NET research hooks.

Default branch remains exact. No ROS deployment or physical passivity claim.
"""
from pathlib import Path
import shutil

def install(source):
    source=Path(source)
    files=['include/dm_motor_bilateral_control/spring_response.hpp',
           'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp',
           'probe/three_motor_rig/fixture.cpp']
    for name in files:
        p=source/name;s=p.read_text();assert 'net_unloading' in s
        s=s.replace('net_unloading','strain_unloading').replace('Net-unloading','Strain-unloading')
        p.chmod(0o644);p.write_text(s)
    target=source/'include/dm_motor_bilateral_control/strain_unloading_memory.hpp'
    assert not target.exists()
    shutil.copy2(Path(__file__).with_name('strain_unloading_memory.hpp'),target)
