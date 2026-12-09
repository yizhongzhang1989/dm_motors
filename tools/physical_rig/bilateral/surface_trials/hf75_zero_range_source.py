"""Extend a copied zero-start HF75 node with an explicit tunable range profile.

Old factories and profiles retain their arithmetic. The new profile uses the
same zero-start helper, saturation, native admission and stopped atomic update.
This source transform does not select or deploy a hardware trial.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source)
    include = root/'include/dm_motor_bilateral_control'
    p = include/'spring_response.hpp'
    text = replace_once(p.read_text(),
        '  static SpringResponse selected_k1000_hf75() {',
        '''  static double surface_range_high(double k) {
    return k<=300. ? std::min(k,35.) : k<500. ?
      35.+15.*(k-300.)/200. : 50.+25.*(k-500.)/500.;
  }
  static SpringResponse selected_surface_range(double k) {
    auto value=selected_range(k,true);
    value.ratio_=surface_range_high(k)/k;
    return value;
  }
  static SpringResponse selected_k1000_hf75() {''')
    p.chmod(0o644)
    p.write_text(text)
    p = include/'ordinary_k20_research_profile.hpp'
    text = replace_once(p.read_text(),
        'inline constexpr const char * hf75_profile =',
        '''inline constexpr const char * surface_zero_profile = "surface_hf75_zero_tunable_v1";
inline bool tunable_selected(const std::string & p) {
  return p==tunable_profile || p==surface_zero_profile;
}
inline constexpr const char * hf75_profile =''')
    text = replace_once(text,
        'inline bool hf75_selected(const std::string & p) {',
        '''inline bool zero_start_selected(const std::string & p) {
  return p==hf75_zero_profile || p==surface_zero_profile;
}
inline bool hf75_selected(const std::string & p) {''')
    text = replace_once(text, '|| p==tunable_profile || hf75_selected(p)',
                        '|| tunable_selected(p) || hf75_selected(p)')
    text = replace_once(text, 'profile==tunable_profile || hf75;',
                        'tunable_selected(profile) || hf75;')
    text = replace_once(text, 'const double ratio = hf75 ? .075 :',
        'const double ratio = profile==surface_zero_profile ? SpringResponse::surface_range_high(k)/k : hf75 ? .075 :')
    p.chmod(0o644)
    p.write_text(text)
    p = root/'src/bilateral_control_node.cpp'
    text = p.read_text()
    old = 'research_profile_==ordinary_k20_research::tunable_profile'
    assert text.count(old) == 3
    text = text.replace(old, 'ordinary_k20_research::tunable_selected(research_profile_)')
    text = replace_once(text,
        'research_profile_!=ordinary_k20_research::tunable_profile',
        '!ordinary_k20_research::tunable_selected(research_profile_)')
    text = replace_once(text,
        'spring_response_.emplace(ordinary_k20_research::hf75_selected(research_profile_) ?',
        'spring_response_.emplace(research_profile_==ordinary_k20_research::surface_zero_profile ? SpringResponse::selected_surface_range(settings_.stiffness) : ordinary_k20_research::hf75_selected(research_profile_) ?')
    text = replace_once(text,
        'auto spring=SpringResponse::selected_range(candidate.stiffness,true);',
        '''auto spring=research_profile_==ordinary_k20_research::surface_zero_profile ?
              SpringResponse::selected_surface_range(candidate.stiffness) :
              SpringResponse::selected_range(candidate.stiffness,true);''')
    text = replace_once(text,
        'if (spring_response_ && spring_response_->enabled()) {\n          if (!synchronized)',
        'if (spring_response_ && (spring_response_->enabled() || research_profile_==ordinary_k20_research::surface_zero_profile)) {\n          if (!synchronized)')
    text = replace_once(text,
        'desired = research_profile_==ordinary_k20_research::hf75_zero_profile ?',
        'desired = ordinary_k20_research::zero_start_selected(research_profile_) ?')
    p.chmod(0o644)
    p.write_text(text)
