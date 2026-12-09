"""Private mode22: bounded A-only assistance from the existing filtered B velocity.

Fixed .06 Nm / .005 rad/s tanh on mode14 B=.65/D=.3. No new filter/state,
hardware node or production setting. Requires offline stability evaluation.
"""
from pathlib import Path
from source_priority import replace_once
from master_assist_observer import install as install_observer


def install(source):
    source = Path(source)
    helper = source / 'probe/three_motor_rig/master_peer_motion_assist.hpp'
    assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    assert s.count('c["progress_assist_mode"].as<int>()==14)') == 2
    s = s.replace('c["progress_assist_mode"].as<int>()==14)',
                  'c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==22)')
    s = replace_once(s, '(c["progress_assist_mode"].as<int>()==14 &&',
        '((c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==22) &&')
    s = replace_once(s, '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
        '  if(c["progress_assist_mode"].as<int>()==22) {\n'
        '    require(c["local_damping"].as<double>()==.65,"Master motion mode requires B=.65");\n'
        '  }\n  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = '#include "master_peer_motion_assist.hpp"\n' + p.read_text()
    s = replace_once(s,
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14;',
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==22;')
    assert s.count('progress_assist_mode!=14)') == 2
    s = s.replace('progress_assist_mode!=14)', 'progress_assist_mode!=14 && progress_assist_mode!=22)')
    token = '              if (progress_assist_mode==6) {'
    s = replace_once(s, token,
        '              if (progress_assist_mode==22) {\n'
        '                const auto boost=surface_research::master_peer_motion_assist(filtered[1],settings.direction);\n'
        '                desired[0].t+=boost[0];\n'
        '                result.output=symmetric_targets(desired,control_samples,limits,settings,1,\n'
        '                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);\n'
        '              }\n' + token)
    token = '          << ", \\\"nearest_feedforward\\\": false, \\\"full_pair_prepublication_gate\\\": 0.8"'
    s = replace_once(s, token,
        '          << (progress_assist_mode==22 ?\n'
        '            ", \\\"master_peer_assist_limit\\\": 0.06, \\\"master_peer_assist_velocity\\\": 0.005, \\\"peer_filter_seconds\\\": 0.008" : "")\n' + token)
    p.chmod(0o644); p.write_text(s)

    install_observer(source,22,1)
