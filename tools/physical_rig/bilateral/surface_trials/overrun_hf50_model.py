"""One separately named model candidate: cap high-frequency stiffness at50.

Static K, transition time, damping, brake, plant, input and guards are retained.
Only the selected range's K>500 dynamic shape changes. No ROS deployment.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'include/dm_motor_bilateral_control/overrun_range_shape.hpp'
    s = replace_once(p.read_text(), '"surface_overrun_range_v1"',
                    '"surface_overrun_range_hf50_v1"')
    s = replace_once(s, '  return 50. + (k - 500.) / 20.;', '  return 50.;')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), 'surface_overrun_range_v1',
                    'surface_overrun_range_hf50_v1')
    p.chmod(0o644); p.write_text(s)
