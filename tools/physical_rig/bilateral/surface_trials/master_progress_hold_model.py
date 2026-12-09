"""Private mode23: finite B-position progress history for bounded A-only assistance.

Fixed .06 Nm, .002 rad progress, .300 s hold, .030 s output response. State lives
only in the copied fixture; no hardware node or production setting is changed.
Requires offline stability evaluation.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    helper = source / 'probe/three_motor_rig/master_progress_hold.hpp'
    assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    assert s.count('c["progress_assist_mode"].as<int>()==14)') == 2
    s = s.replace('c["progress_assist_mode"].as<int>()==14)',
                  'c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==23)')
    s = replace_once(s, '(c["progress_assist_mode"].as<int>()==14 &&',
        '((c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==23) &&')
    s = replace_once(s, '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '  if(c["progress_assist_mode"].as<int>()==23) {\n'
        '    require(c["local_damping"].as<double>()==.65,"Master motion mode requires B=.65");\n'
        '  }\n  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = '#include "master_progress_hold.hpp"\n' + p.read_text()
    s = replace_once(s,
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14;',
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==23;')
    assert s.count('progress_assist_mode!=14)') == 2
    s = s.replace('progress_assist_mode!=14)', 'progress_assist_mode!=14 && progress_assist_mode!=23)')
    s = replace_once(s,'    surface_research::CommonWashoutDamper common_washout;',
        '    surface_research::CommonWashoutDamper common_washout;\n    surface_research::MasterProgressHold master_progress_hold;')
    s = replace_once(s,'common_washout.reset();','common_washout.reset(); master_progress_hold.reset();')
    token = '              if (progress_assist_mode==6) {'
    branch = """              if (progress_assist_mode==23) {
                const auto observer_base=result.output;
                const auto boost=master_progress_hold.update(synchronized->time,synchronized->position[1],settings.direction);
                desired[0].t+=boost[0];
                result.output=symmetric_targets(desired,control_samples,limits,settings,1,
                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);
                for(size_t oi=0;oi<2;++oi) {
                  const auto base=dm_motor::decode_mit(bench_control::wire(oi+1,observer_base.targets[oi],limits[oi]),limits[oi].mapping);
                  const auto full=dm_motor::decode_mit(bench_control::wire(oi+1,result.output.targets[oi],limits[oi]),limits[oi].mapping);
                  research_power_observer::control(k,oi,boost[oi],synchronized->position[1],synchronized->time,base.t,full.t,
                    base.p==full.p && base.v==full.v && base.kp==full.kp && base.kd==full.kd);
                }
              }
"""
    s = replace_once(s, token, branch + token)
    token = '          << ", \\\"nearest_feedforward\\\": false, \\\"full_pair_prepublication_gate\\\": 0.8"'
    s = replace_once(s, token,
        '          << (progress_assist_mode==23 ?\n'
        '            ", \\\"master_progress_assist_limit\\\": 0.06, \\\"master_progress_threshold\\\": 0.002, \\\"master_progress_hold\\\": 0.300, \\\"master_progress_tau\\\": 0.030, \\\"master_progress_max_gap\\\": 0.020" : "")\n' + token)
    p.chmod(0o644); p.write_text(s)
