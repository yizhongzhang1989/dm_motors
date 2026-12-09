"""Private mode25: confirmed A displacement drives finite B-only assistance.

Extends the exact saved mode23 source, retaining the original helper and core.
Same .06 Nm / .002 rad / .300 s / .030 s, local B=.65 and cross D=.3.
No hardware node, production changes, or passivity claim.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    helper = source / 'probe/three_motor_rig/slave_progress_hold.hpp'
    assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    token = 'c["progress_assist_mode"].as<int>()==23)'
    assert s.count(token) == 4
    s = s.replace(token, 'c["progress_assist_mode"].as<int>()==23 || c["progress_assist_mode"].as<int>()==25)')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = '#include "slave_progress_hold.hpp"\n' + p.read_text()
    s = replace_once(s, 'c["progress_assist_mode"].as<int>()==23;',
                    'c["progress_assist_mode"].as<int>()==23 || c["progress_assist_mode"].as<int>()==25;')
    assert s.count('progress_assist_mode!=23)') == 2
    s = s.replace('progress_assist_mode!=23)', 'progress_assist_mode!=23 && progress_assist_mode!=25)')
    s = replace_once(s, '    surface_research::MasterProgressHold master_progress_hold;',
        '    surface_research::MasterProgressHold master_progress_hold;\n'
        '    surface_research::SlaveProgressHold slave_progress_hold;')
    s = replace_once(s, 'master_progress_hold.reset();',
                    'master_progress_hold.reset(); slave_progress_hold.reset();')
    branch = '''              if (progress_assist_mode==25) {
                const auto observer_base=result.output;
                const auto boost=slave_progress_hold.update(synchronized->time,synchronized->position[0],settings.direction);
                desired[1].t+=boost[1];
                result.output=symmetric_targets(desired,control_samples,limits,settings,1,
                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);
                for(size_t oi=0;oi<2;++oi) {
                  const auto base=dm_motor::decode_mit(bench_control::wire(oi+1,observer_base.targets[oi],limits[oi]),limits[oi].mapping);
                  const auto full=dm_motor::decode_mit(bench_control::wire(oi+1,result.output.targets[oi],limits[oi]),limits[oi].mapping);
                  research_power_observer::control(k,oi,boost[oi],synchronized->position[0],synchronized->time,base.t,full.t,
                    base.p==full.p && base.v==full.v && base.kp==full.kp && base.kd==full.kd);
                }
              }
'''
    s = replace_once(s, '              if (progress_assist_mode==6) {',
                    branch + '              if (progress_assist_mode==6) {')
    s = replace_once(s, '          << (progress_assist_mode==23 ?',
                    '          << ((progress_assist_mode==23 || progress_assist_mode==25) ?')
    p.chmod(0o644); p.write_text(s)
