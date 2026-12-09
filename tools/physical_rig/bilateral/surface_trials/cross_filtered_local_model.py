"""Private mode16: cross native B=.4/D=.3 plus .25 filtered local damping.

Reuses each existing 8 ms acquisition-clock velocity filter. Same-instant
local coefficient is .65, but native KD stays .7. No new filter, assistance,
ROS node or production setting. Actual delayed stability must be tested.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), '  bool research_cross_velocity_only{false};',
        '  bool research_cross_velocity_only{false};\n'
        '  bool research_cross_filtered_local{false};')
    p.chmod(0o644); p.write_text(s)
    p = source / 'src/bilateral.cpp'
    s = replace_once(p.read_text(), 'void Settings::validate() const\n{',
        'void Settings::validate() const\n{\n'
        '  if (research_cross_filtered_local && (!research_cross_velocity_only ||\n'
        '      coupling_damping + local_damping <= 0)) {\n'
        '    throw std::invalid_argument("Filtered local damping requires cross velocity mode with positive native KD");\n'
        '  }')
    token = '    result[1].v = settings.direction * peer_ratio * latest_reference[0].velocity;\n  }'
    s = replace_once(s, token, token + '\n'
        '  if (settings.research_cross_filtered_local) {\n'
        '    if (gains.kd <= 0) {throw std::invalid_argument("Filtered local damping requires positive native KD");}\n'
        '    for (size_t i = 0; i < 2; ++i) {\n'
        '      result[i].v -= (.25 / gains.kd) * latest_reference[i].velocity;\n'
        '    }\n'
        '  }')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    assert s.count('c["progress_assist_mode"].as<int>()==14)') == 2
    s = s.replace('c["progress_assist_mode"].as<int>()==14)',
        'c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==16)')
    token = '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);'
    s = replace_once(s, token,
        '  if(c["progress_assist_mode"].as<int>()==16) {\n'
        '    require(c["local_damping"].as<double>()==.4,"Filtered local mode requires base B=.4");\n'
        '  }\n' + token)
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(),
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14;',
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==16;\n'
        '    settings.research_cross_filtered_local=c["progress_assist_mode"].as<int>()==16;')
    assert s.count('progress_assist_mode!=14)') == 2
    s = s.replace('progress_assist_mode!=14)', 'progress_assist_mode!=14 && progress_assist_mode!=16)')
    token = '          << ", \\\"nearest_feedforward\\\": false, \\\"full_pair_prepublication_gate\\\": 0.8"'
    s = replace_once(s, token,
        '          << (settings.research_cross_filtered_local ?\n'
        '            ", \\\"extra_filtered_local_B\\\": 0.25, \\\"nominal_total_local_B\\\": 0.65, \\\"local_filter_seconds\\\": 0.008" : "")\n' + token)
    p.chmod(0o644); p.write_text(s)
