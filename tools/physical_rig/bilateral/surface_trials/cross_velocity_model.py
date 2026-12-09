"""Private mode14 model: peer velocity feedforward with native B+D damping.

The host spring, eight-ms peer filters and all physical/protocol guards stay.
This changes dynamics; equal DC damping is not a delayed-passivity guarantee.
No production source or ROS node is installed.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), 'struct Settings\n{',
                     'struct Settings\n{\n  bool research_cross_velocity_only{false};')
    p.chmod(0o644); p.write_text(s)
    p = source / 'src/bilateral.cpp'
    s = replace_once(p.read_text(),
        'return {0, 2 * settings.coupling_damping + settings.local_damping};',
        'return {0, (settings.research_cross_velocity_only ? 1. : 2.) * '
        'settings.coupling_damping + settings.local_damping};')
    s = replace_once(s, 'void Settings::validate() const\n{',
        'void Settings::validate() const\n{\n'
        '  if (research_cross_velocity_only && (control_mode != ControlMode::DifferentialTorque ||\n'
        '      coupling_mode != CouplingMode::Bilateral)) {\n'
        '    throw std::invalid_argument("Cross velocity requires bilateral host spring");\n'
        '  }')
    # This branch runs after the original shared positions have been constructed.
    token = '    result[0].v = ratio * latest_reference[0].velocity;\n  }'
    s = replace_once(s, token, token + '\n'
        '  if (settings.research_cross_velocity_only) {\n'
        '    const double peer_ratio = gains.kd == 0 ? 0 : settings.coupling_damping / gains.kd;\n'
        '    result[0].v = settings.direction * peer_ratio * latest_reference[1].velocity;\n'
        '    result[1].v = settings.direction * peer_ratio * latest_reference[0].velocity;\n'
        '  }')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    # Exactly two mode-list sites: selected modes and fixed K500 settings.
    assert s.count('c["progress_assist_mode"].as<int>()==13)') == 2
    s = s.replace('c["progress_assist_mode"].as<int>()==13)',
                  'c["progress_assist_mode"].as<int>()==13 || c["progress_assist_mode"].as<int>()==14)')
    s = replace_once(s, 'native_gains(s).kd==2*s.coupling_damping+s.local_damping',
        'native_gains(s).kd==(s.research_cross_velocity_only ? 1. : 2.)*s.coupling_damping+s.local_damping')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    Settings settings;',
        '    Settings settings;\n'
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14;')
    assert s.count('progress_assist_mode!=13)') == 2
    s = s.replace('progress_assist_mode!=13)', 'progress_assist_mode!=13 && progress_assist_mode!=14)')
    p.chmod(0o644); p.write_text(s)
