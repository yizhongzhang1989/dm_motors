"""Add an opt-in zero-memory startup to the frozen HF75 research node.

Reuses the tested zero_start_reference helper. Existing profile arithmetic,
fixed gains, lifecycle, native torque admission and stopped-only tuning remain
unchanged. This transform does not deploy or authorize hardware execution.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source)
    include = root/'include/dm_motor_bilateral_control'
    p = include/'ordinary_k20_research_profile.hpp'
    text = replace_once(p.read_text(),
        'inline constexpr const char * hf75_profile = "surface_k1000_hf75_v1";',
        '''inline constexpr const char * hf75_profile = "surface_k1000_hf75_v1";
inline constexpr const char * hf75_zero_profile = "surface_k1000_hf75_zero_v1";
inline bool hf75_selected(const std::string & p) {
  return p==hf75_profile || p==hf75_zero_profile;
}''')
    text = replace_once(text, '|| p==hf75_profile);}', '|| hf75_selected(p));}')
    text = replace_once(text, 'const bool hf75 = profile==hf75_profile;',
                        'const bool hf75 = hf75_selected(profile);')
    p.chmod(0o644)
    p.write_text(text)
    (include/'zero_start_spring.hpp').write_bytes(
        Path(__file__).with_name('zero_start_spring.hpp').read_bytes())
    p = root/'src/bilateral_control_node.cpp'
    text = replace_once(p.read_text(),
        '#include "dm_motor_bilateral_control/spring_response.hpp"',
        '#include "dm_motor_bilateral_control/spring_response.hpp"\n'
        '#include "dm_motor_bilateral_control/zero_start_spring.hpp"')
    selected = 'research_profile_==ordinary_k20_research::hf75_profile'
    assert text.count(selected) == 3
    text = text.replace(selected, 'ordinary_k20_research::hf75_selected(research_profile_)')
    text = replace_once(text,
        '          desired = spring_response_->reference(desired, *synchronized, settings_);',
        '''          desired = research_profile_==ordinary_k20_research::hf75_zero_profile ?
            surface_research::zero_start_reference(*spring_response_, desired, *synchronized, settings_) :
            spring_response_->reference(desired, *synchronized, settings_);''')
    p.chmod(0o644)
    p.write_text(text)
