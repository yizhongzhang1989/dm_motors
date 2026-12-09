"""Opt-in peer-only velocity reference for the isolated zero-start ROS node.

This changes dynamics. Matching instantaneous damping is not a passivity or
usability claim when peer feedback is delayed. Never installs the production
package; all original profiles and pair/source/stop guards remain selected.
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
    token = '    result[0].v = ratio * latest_reference[0].velocity;\n  }'
    s = replace_once(s, token, token + '\n'
        '  if (settings.research_cross_velocity_only) {\n'
        '    const double peer_ratio = gains.kd == 0 ? 0 : settings.coupling_damping / gains.kd;\n'
        '    result[0].v = settings.direction * peer_ratio * latest_reference[1].velocity;\n'
        '    result[1].v = settings.direction * peer_ratio * latest_reference[0].velocity;\n'
        '  }')
    p.chmod(0o644); p.write_text(s)
    p = source / 'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s = replace_once(p.read_text(),
        'inline bool tunable_selected(const std::string & p)',
        'inline constexpr const char * cross_velocity_profile = "surface_cross_velocity_v1";\n'
        'inline bool zero_start_selected(const std::string & p) {return p==zero_start_profile || p==cross_velocity_profile;}\n'
        'inline bool tunable_selected(const std::string & p)')
    s = replace_once(s, 'p==common_profile || p==zero_start_profile;',
        'p==common_profile || zero_start_selected(p);')
    s = replace_once(s, '  const bool tunable = tunable_selected(profile);',
        '  const bool tunable = tunable_selected(profile);\n'
        '  const bool cross_velocity = profile==cross_velocity_profile;\n'
        '  if (settings.research_cross_velocity_only != cross_velocity)\n'
        '    throw std::invalid_argument("Cross velocity flag / profile mismatch");')
    s = replace_once(s, '(tunable ? 2.*D+B : 1.)',
        '(tunable ? (cross_velocity ? D+B : 2.*D+B) : 1.)')
    p.chmod(0o644); p.write_text(s)
    p = source / 'src/bilateral_control_node.cpp'
    s = replace_once(p.read_text(),
        '    research_ordinary_k20_ = ordinary_k20_research::selected(research_profile_);',
        '    settings_.research_cross_velocity_only = research_profile_==ordinary_k20_research::cross_velocity_profile;\n'
        '    research_ordinary_k20_ = ordinary_k20_research::selected(research_profile_);')
    old = 'research_profile_==ordinary_k20_research::zero_start_profile'
    assert s.count(old) == 2
    s = s.replace(old, 'ordinary_k20_research::zero_start_selected(research_profile_)')
    p.chmod(0o644); p.write_text(s)
