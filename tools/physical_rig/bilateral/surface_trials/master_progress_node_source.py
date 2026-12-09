"""Install fixed, opt-in master progress assistance in a private node copy.

The exact model helper is reused. This adapter does not deploy the node or
authorize hardware. Other profiles retain their original behavior.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    helper = Path(__file__).with_name('master_progress_hold.hpp')
    (source/'include/dm_motor_bilateral_control/master_progress_hold.hpp').write_bytes(helper.read_bytes())
    p = source/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s = replace_once(p.read_text(),
        'inline bool zero_start_selected(const std::string & p) {return p==zero_start_profile || p==cross_velocity_profile;}',
        'inline constexpr const char * master_progress_profile = "surface_master_progress_v1";\n'
        'inline bool cross_velocity_selected(const std::string & p) {return p==cross_velocity_profile || p==master_progress_profile;}\n'
        'inline bool zero_start_selected(const std::string & p) {return p==zero_start_profile || cross_velocity_selected(p);}')
    s = replace_once(s, 'const bool cross_velocity = profile==cross_velocity_profile;',
        'const bool cross_velocity = cross_velocity_selected(profile);\n'
        '  if (profile==master_progress_profile && (settings.stiffness!=500. ||\n'
        '      settings.local_damping!=.65 || settings.coupling_damping!=.3))\n'
        '    throw std::invalid_argument("Master progress research profile requires fixed K500/B0.65/D0.3");')
    p.chmod(0o644); p.write_text(s)
    p = source/'src/bilateral_control_node.cpp'
    s = replace_once(p.read_text(), '#include "dm_motor_bilateral_control/zero_start_spring.hpp"',
        '#include "dm_motor_bilateral_control/zero_start_spring.hpp"\n'
        '#include "dm_motor_bilateral_control/master_progress_hold.hpp"')
    s = replace_once(s, 'settings_.research_cross_velocity_only = research_profile_==ordinary_k20_research::cross_velocity_profile;',
        'settings_.research_cross_velocity_only = ordinary_k20_research::cross_velocity_selected(research_profile_);')
    s = replace_once(s, '    if (common_velocity_response_) {common_velocity_response_->reset();}',
        '    if (common_velocity_response_) {common_velocity_response_->reset();}\n'
        '    master_progress_hold_.reset();')
    s = replace_once(s, '    if (spring_response_ && spring_response_->parallel_enabled()) {spring_response_->reset();}',
        '    if (spring_response_ && spring_response_->parallel_enabled()) {spring_response_->reset();}\n'
        '    master_progress_hold_.reset();')
    s = replace_once(s,
        '        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,\n          synchronized);',
        '        if (research_profile_==ordinary_k20_research::master_progress_profile) {\n'
        '          if (!synchronized) {throw std::runtime_error("Master progress requires common-time feedback");}\n'
        '          const auto assist=master_progress_hold_.update(synchronized->time,synchronized->position[1],settings_.direction);\n'
        '          desired[0].t+=assist[0];\n'
        '        }\n'
        '        output_ = symmetric_targets(desired, latest(), limits_, settings_, recovery_.scale, disturbance,\n          synchronized);')
    s = replace_once(s, '  std::optional<CommonVelocityResponse> common_velocity_response_;',
        '  std::optional<CommonVelocityResponse> common_velocity_response_;\n'
        '  surface_research::MasterProgressHold master_progress_hold_;')
    p.chmod(0o644); p.write_text(s)
