"""Install a separate continuous transition-time map; preserve old profiles."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source)
    p = root/'include/dm_motor_bilateral_control/spring_response.hpp'
    s = replace_once(p.read_text(), '  static SpringResponse selected_maxwell7ms()',
        '''  static double slow_transition_tau(double k) {
    return k<=300. ? .5 : k<500. ? .5+(k-300.)/400. : 1.+(k-500.)/1000.;
  }
  static SpringResponse selected_slow_transition(double k) {
    auto v=selected_range(k,true);v.tau_=slow_transition_tau(k);return v;
  }
  static SpringResponse selected_maxwell7ms()''')
    p.chmod(0o644); p.write_text(s)
    p = root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    s = replace_once(p.read_text(),
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile;}',
        'inline constexpr const char * slow_profile = "surface_slow_transition_v1";\n'
        'inline bool tunable_selected(const std::string & p) {return p==tunable_profile || p==common_profile || p==slow_profile;}')
    s = replace_once(s, '  const double tau = margin ?',
        '  const double tau = profile==slow_profile ? SpringResponse::slow_transition_tau(k) : margin ?')
    p.chmod(0o644); p.write_text(s)
    p = root/'src/bilateral_control_node.cpp'; s = p.read_text()
    marker = '        spring_response_.emplace((research_profile_=="continuous_shelf_v1" || settings_.research_margin_064) ?'
    s = replace_once(s, marker,
        '        spring_response_.emplace(research_profile_==ordinary_k20_research::slow_profile ? SpringResponse::selected_slow_transition(settings_.stiffness) : (research_profile_=="continuous_shelf_v1" || settings_.research_margin_064) ?')
    s = replace_once(s, '            auto spring=SpringResponse::selected_range(candidate.stiffness,true);',
        '            auto spring=research_profile_==ordinary_k20_research::slow_profile ? SpringResponse::selected_slow_transition(candidate.stiffness) : SpringResponse::selected_range(candidate.stiffness,true);')
    p.chmod(0o644); p.write_text(s)
