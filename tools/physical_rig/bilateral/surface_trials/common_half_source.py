"""Add a separately named, fixed common-velocity response to a copied node.

The original surface profile remains unchanged. No hardware commands or deploy.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source=Path(source)
    p=source/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s=p.read_text()
    s=replace_once(s,'inline constexpr const char * tunable_profile = "surface_tunable_v1";',
        'inline constexpr const char * tunable_profile = "surface_tunable_v1";\n'
        'inline constexpr const char * common_profile = "surface_common_half_v1";\n'
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile;}')
    s=replace_once(s,'|| p==tunable_profile);','|| tunable_selected(p));')
    s=replace_once(s,'const bool tunable = profile==tunable_profile;',
        'const bool tunable = tunable_selected(profile);\n'
        '  const double common_ratio = profile==common_profile ? .5 : 1.;')
    s=replace_once(s,'shape.common_ratio != 1. ||','shape.common_ratio != common_ratio ||')
    p.chmod(0o644);p.write_text(s)
    p=source/'src/bilateral_control_node.cpp';s=p.read_text()
    assert s.count('research_profile_==ordinary_k20_research::tunable_profile')==3
    s=s.replace('research_profile_==ordinary_k20_research::tunable_profile','ordinary_k20_research::tunable_selected(research_profile_)')
    s=replace_once(s,'research_profile_!=ordinary_k20_research::tunable_profile','!ordinary_k20_research::tunable_selected(research_profile_)')
    s=replace_once(s,'!common_velocity_response_ || common_velocity_response_->enabled())',
        '!common_velocity_response_ || common_velocity_response_->ratio()!=shape.common_ratio ||\n'
        '        common_velocity_response_->transition_time()!=shape.common_transition_time)')
    p.chmod(0o644);p.write_text(s)
