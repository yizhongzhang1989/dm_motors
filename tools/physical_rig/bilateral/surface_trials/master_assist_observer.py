"""Register a copied master-assist branch with the existing passive observer.

No controller target is changed. Old observer column names raw_difference and
selected_input_difference now carry the selected source's raw/filtered velocity;
the registration metadata explicitly identifies that source axis.
"""
from pathlib import Path
from source_priority import replace_once


def install(source, mode, velocity_axis):
    assert (mode, velocity_axis) in ((21, 0), (22, 1))
    p = Path(source) / 'probe/three_motor_rig/fixture.cpp'
    text = p.read_text()
    start = f'              if (progress_assist_mode=={mode}) {{\n'
    text = replace_once(text, start, start + '                const auto observer_base=result.output;\n')
    begin = text.index(start)
    end = text.index('              }', begin)
    code = f'''                const double observer_source_velocity=std::clamp(
                  latest[{velocity_axis}].velocity+limits[{velocity_axis}].mapping.v/4095.,
                  -limits[{velocity_axis}].mapping.v,limits[{velocity_axis}].mapping.v);
                for(size_t oi=0;oi<2;++oi) {{
                  const auto base=dm_motor::decode_mit(bench_control::wire(oi+1,observer_base.targets[oi],limits[oi]),limits[oi].mapping);
                  const auto full=dm_motor::decode_mit(bench_control::wire(oi+1,result.output.targets[oi],limits[oi]),limits[oi].mapping);
                  research_power_observer::control(k,oi,boost[oi],observer_source_velocity,filtered[{velocity_axis}],base.t,full.t,
                    base.p==full.p && base.v==full.v && base.kp==full.kp && base.kd==full.kd);
                }}
'''
    text = text[:end] + code + text[end:]
    p.chmod(0o644)
    p.write_text(text)
