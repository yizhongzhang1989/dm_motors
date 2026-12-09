"""Private mode21: bounded A-only assistance from the existing filtered A velocity.

Fixed .06 Nm / .005 rad/s tanh on mode14 B=.65/D=.3. No new filter/state,
hardware node or production setting. Requires offline stability evaluation.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    helper = source / 'probe/three_motor_rig/master_motion_assist.hpp'
    assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    assert s.count('c["progress_assist_mode"].as<int>()==14)') == 2
    s = s.replace('c["progress_assist_mode"].as<int>()==14)',
                  'c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==21)')
    s = replace_once(s, '(c["progress_assist_mode"].as<int>()==14 &&',
        '((c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==21) &&')
    s = replace_once(s, '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '  if(c["progress_assist_mode"].as<int>()==21) {\n'
        '    require(c["local_damping"].as<double>()==.65,"Master motion mode requires B=.65");\n'
        '  }\n  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = '#include "master_motion_assist.hpp"\n' + p.read_text()
    s = replace_once(s,
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14;',
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==21;')
    assert s.count('progress_assist_mode!=14)') == 2
    s = s.replace('progress_assist_mode!=14)', 'progress_assist_mode!=14 && progress_assist_mode!=21)')
    token = '              if (progress_assist_mode==6) {'
    s = replace_once(s, token,
        '              if (progress_assist_mode==21) {\n'
        '                const auto boost=surface_research::master_motion_assist(filtered[0],settings.direction);\n'
        '                desired[0].t+=boost[0];\n'
        '                result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '              }\n' + token)
    token = '          << ", \\\"nearest_feedforward\\\": false, \\\"full_pair_prepublication_gate\\\": 0.8"'
    s = replace_once(s, token,
        '          << (progress_assist_mode==21 ?\n'
        '            ", \\\"master_assist_limit\\\": 0.06, \\\"master_assist_velocity\\\": 0.005, \\\"master_filter_seconds\\\": 0.008" : "")\n' + token)
    p.chmod(0o644); p.write_text(s)
