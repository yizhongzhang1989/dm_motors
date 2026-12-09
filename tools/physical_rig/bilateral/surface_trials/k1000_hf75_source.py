"""Install one fixed diagnostic profile into a copied, frozen tunable package.

No launch, deployment or hardware admission. Existing profiles keep their
coefficient maps and update arithmetic. The new profile changes only HF50 to
HF75 at K1000/T1.5/B.5/D.25; the original guards remain in the node.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source)
    p = root/'include/dm_motor_bilateral_control/spring_response.hpp'
    text = replace_once(p.read_text(), '  static SpringResponse selected_maxwell7ms()',
        '''  static SpringResponse selected_k1000_hf75() {
    auto value=selected_range(1000.,true);
    value.ratio_=.075;
    return value;
  }
  static SpringResponse selected_maxwell7ms()''')
    p.chmod(0o644)
    p.write_text(text)
    p = root/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    text = replace_once(p.read_text(),
        'inline constexpr const char * tunable_profile = "surface_tunable_v1";',
        'inline constexpr const char * tunable_profile = "surface_tunable_v1";\n'
        'inline constexpr const char * hf75_profile = "surface_k1000_hf75_v1";')
    text = replace_once(text, '|| p==tunable_profile);}',
                        '|| p==tunable_profile || p==hf75_profile);}')
    text = replace_once(text, '  const bool tunable = profile==tunable_profile;',
        '''  const bool hf75 = profile==hf75_profile;
  if (hf75 && (settings.stiffness!=1000. || settings.local_damping!=.5 ||
    settings.coupling_damping!=.25 || shape.ratio!=.075 || shape.transition_time!=1.5))
    throw std::invalid_argument("HF75 diagnostic requires fixed K1000/HF75/T1.5/B.5/D.25");
  const bool tunable = profile==tunable_profile || hf75;''')
    text = replace_once(text, '  const double ratio = continuous ?',
                        '  const double ratio = hf75 ? .075 : continuous ?')
    p.chmod(0o644)
    p.write_text(text)
    p = root/'src/bilateral_control_node.cpp'
    text = replace_once(p.read_text(),
        'settings_.research_margin_064 = research_profile_=="continuous_margin064_v1" || research_profile_==ordinary_k20_research::tunable_profile;',
        'settings_.research_margin_064 = research_profile_=="continuous_margin064_v1" || research_profile_==ordinary_k20_research::tunable_profile || research_profile_==ordinary_k20_research::hf75_profile;')
    text = replace_once(text,
        '        spring_response_.emplace((research_profile_=="continuous_shelf_v1" || settings_.research_margin_064) ?',
        '        spring_response_.emplace(research_profile_==ordinary_k20_research::hf75_profile ? SpringResponse::selected_k1000_hf75() : (research_profile_=="continuous_shelf_v1" || settings_.research_margin_064) ?')
    text = replace_once(text,
        '        (research_profile_==ordinary_k20_research::tunable_profile ?',
        '        ((research_profile_==ordinary_k20_research::tunable_profile || research_profile_==ordinary_k20_research::hf75_profile) ?')
    p.chmod(0o644)
    p.write_text(text)
