"""Install the separately named HF60 candidate in a copied research package.

Existing profile maps, update arithmetic, saturation and native torque guards
are preserved. This helper never launches or deploys a controller.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source)
    p = root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s = p.read_text()
    s = replace_once(s,
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile;}',
        'inline constexpr const char * hf60_profile = "surface_hf60_v1";\n'
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==hf60_profile;}')
    s = replace_once(s, 'continuous ? SpringResponse::range_high(k)/k :',
        'continuous ? (profile==hf60_profile ? SpringResponse::range_high60(k) : SpringResponse::range_high(k))/k :')
    p.chmod(0o644); p.write_text(s)
    p = root/'include/dm_motor_bilateral_control/spring_response.hpp'
    s = p.read_text()
    s = replace_once(s, '  static double range_tau(double k) {',
        '  static double range_high60(double k) {\n'
        '    return k<=300. ? 35. : k<500. ? 35.+25.*(k-300.)/200. : 60.;\n'
        '  }\n  static double range_tau(double k) {')
    s = replace_once(s, 'selected_range(double k, bool margin=false)',
        'selected_range(double k, bool margin=false, bool hf60=false)')
    s = replace_once(s, 'v.ratio_=range_high(k)/k;',
        'v.ratio_=(hf60 ? range_high60(k) : range_high(k))/k;')
    p.chmod(0o644); p.write_text(s)
    p = root/'src/bilateral_control_node.cpp'; s = p.read_text()
    s = replace_once(s,
        'SpringResponse::selected_range(settings_.stiffness,settings_.research_margin_064)',
        'SpringResponse::selected_range(settings_.stiffness,settings_.research_margin_064,research_profile_==ordinary_k20_research::hf60_profile)')
    s = replace_once(s, 'SpringResponse::selected_range(candidate.stiffness,true)',
        'SpringResponse::selected_range(candidate.stiffness,true,research_profile_==ordinary_k20_research::hf60_profile)')
    p.chmod(0o644); p.write_text(s)
