"""Bind the two-bin memory variant to its own stopped-tunable research profile."""
from pathlib import Path
from interval_memory_source import install as install_spring
from source_priority import replace_once


def install(source):
    root = Path(source)
    install_spring(root)
    p = root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s = replace_once(p.read_text(),
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile;}',
        'inline constexpr const char * interval_profile = "surface_interval_memory_v1";\n'
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==interval_profile;}')
    p.chmod(0o644); p.write_text(s)
    p = root/'src/bilateral_control_node.cpp'; s = p.read_text()
    token = '        spring_response_.emplace((research_profile_=="continuous_shelf_v1" || settings_.research_margin_064) ? SpringResponse::selected_range(settings_.stiffness,settings_.research_margin_064) : settings_.stiffness==20. ? ordinary_k20_research::spring() : SpringResponse::selected_shelf50(settings_.stiffness));'
    s = replace_once(s, token, token+'\n'
        '        if (research_profile_==ordinary_k20_research::interval_profile) {spring_response_->select_interval_memory(50./65535.);}')
    token = '            auto spring=SpringResponse::selected_range(candidate.stiffness,true);'
    s = replace_once(s, token, token+'\n'
        '            if (research_profile_==ordinary_k20_research::interval_profile) {spring.select_interval_memory(50./65535.);}')
    s = replace_once(s, '        response->parallel_enabled() || response->two_tap_position() ||',
        '        response->parallel_enabled() || response->two_tap_position() ||\n'
        '        response->memory_margin()!=(research_profile_==ordinary_k20_research::interval_profile ? 50./65535. : 0.) ||')
    token = '    if (spring_response_ && spring_response_->parallel_enabled()) {\n      std::ostringstream diagnostic;'
    if token not in s:
        # Locate the state-message branch without changing other reset/commit paths.
        marker = '    if (spring_response_ && spring_response_->enabled()) {\n      state.message +='
        s = replace_once(s, marker,
            '    if (research_profile_==ordinary_k20_research::interval_profile) {\n'
            '      state.message += "; nonlinear slow-memory interval margin=2 position bins";\n'
            '    }\n'+marker)
    p.chmod(0o644); p.write_text(s)
