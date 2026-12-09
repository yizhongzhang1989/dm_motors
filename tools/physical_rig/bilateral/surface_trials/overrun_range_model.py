"""Install one explicit range candidate on the original132 B-brake model.

Legacy fixed profiles retain their checks. Neither rejected phase133 brake is
used. This adapter does not install a ROS node or admit hardware execution.
"""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source = Path(source)
    inc = source / 'include/dm_motor_bilateral_control'
    helper = inc / 'overrun_range_shape.hpp'
    assert not helper.exists()
    inc.chmod(0o755)
    shutil.copy2(Path(__file__).with_name(helper.name), helper)

    def save(path, text):
        path.chmod(0o644)
        path.write_text(text)

    p = inc / 'bilateral.hpp'
    save(p, replace_once(p.read_text(), 'struct Settings\n{',
                        'struct Settings\n{\n  bool research_overrun_range{false};'))
    p = source / 'src/bilateral.cpp'
    s = replace_once(p.read_text(), '#include <algorithm>',
                    '#include <algorithm>\n#include "dm_motor_bilateral_control/overrun_range_shape.hpp"')
    s = replace_once(s, 'void Settings::validate() const\n{',
                    'void Settings::validate() const\n{\n'
                    '  if (research_overrun_range) {\n'
                    '    overrun_range::validate(stiffness,local_damping,coupling_damping);\n'
                    '    if (!research_slave_overrun_brake || research_native_dc015 ||\n'
                    '      research_t7_cp82d32_26 || friction_compensation_fraction!=0. ||\n'
                    '      extra_viscous_velocity_limit!=0.)\n'
                    '    {throw std::invalid_argument("Range requires original B brake without assistance");}\n'
                    '  }')
    s = replace_once(s, 'coupling_mode != CouplingMode::Bilateral || stiffness != 200. ||\n'
                    '    local_damping != .5 || coupling_damping != .25 || !research_margin_064 ||',
                    'coupling_mode != CouplingMode::Bilateral ||\n'
                    '    (!research_overrun_range && (stiffness != 200. || local_damping != .5 || coupling_damping != .25)) ||\n'
                    '    !research_margin_064 ||')
    save(p, s)
    p = inc / 'spring_response.hpp'
    s = replace_once(p.read_text(), '#include <cmath>',
                    '#include <cmath>\n#include "dm_motor_bilateral_control/overrun_range_shape.hpp"')
    s = replace_once(s, '  static SpringResponse selected_surface_range(double k) {',
                    '  static SpringResponse selected_overrun_range(double k) {\n'
                    '    auto value=selected_range(k,true);\n'
                    '    value.ratio_=overrun_range::high(k)/k;\n'
                    '    value.tau_=overrun_range::tau(k);\n'
                    '    return value;\n'
                    '  }\n  static SpringResponse selected_surface_range(double k) {')
    save(p, s)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  Selection s; s.contact_input=',
                    '  const bool range=c["research_profile"] && c["research_profile"].as<std::string>()==\n'
                    '    dm_motor_bilateral_control::overrun_range::profile;\n'
                    '  Selection s; s.contact_input=')
    old = '  require(s.stiffness==200. && c["local_damping"].as<double>()==.5 && c["coupling_damping"].as<double>()==.25 && c["spring_transition_time"].as<double>()==.5,"Offline HF comparison fixedK200/B.5D.25/tau.5 only");'
    s = replace_once(s, old, '  if (range) {\n'
                    '    namespace shape=dm_motor_bilateral_control::overrun_range;\n'
                    '    shape::validate(s.stiffness,c["local_damping"].as<double>(),c["coupling_damping"].as<double>());\n'
                    '    require(s.contact_input && c["slave_overrun_brake"].IsScalar() &&\n'
                    '      c["slave_overrun_brake"].as<bool>() &&\n'
                    '      c["spring_high_frequency_ratio"].as<double>()==shape::high(s.stiffness)/s.stiffness &&\n'
                    '      c["spring_transition_time"].as<double>()==shape::tau(s.stiffness),"Exact range shape and B brake required");\n'
                    '  } else {\n'+old+'\n  }')
    s = replace_once(s, 'c["research_profile"].as<std::string>()=="offline_unloaded_K200_HF35_45_55_v1",',
                    '(range || c["research_profile"].as<std::string>()=="offline_unloaded_K200_HF35_45_55_v1"),')
    s = replace_once(s, '  if (c["slave_overrun_brake"]) {', '  if (c["slave_overrun_brake"] && !range) {')
    save(p, s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    const auto selected_shape=SpringResponse::selected_unloaded_k200_hf_comparison',
                    '    const bool overrun_range_selected=c["research_profile"] &&\n'
                    '      c["research_profile"].as<std::string>()==overrun_range::profile;\n'
                    '    const auto selected_shape=overrun_range_selected ? SpringResponse::selected_overrun_range(number("stiffness",0.)) : SpringResponse::selected_unloaded_k200_hf_comparison')
    s = replace_once(s, '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;',
                    '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;\n'
                    '    settings.research_overrun_range=overrun_range_selected;')
    s = replace_once(s, '    SpringResponse spring_response = ordinary_c26.enabled ? SpringResponse::selected_unloaded_k200_hf_comparison',
                    '    SpringResponse spring_response = overrun_range_selected ? SpringResponse::selected_overrun_range(settings.stiffness) : ordinary_c26.enabled ? SpringResponse::selected_unloaded_k200_hf_comparison')
    token = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    s = replace_once(s, token,
                    '          << (settings.research_overrun_range ? ", \\\"overrun_range_profile\\\": \\\"surface_overrun_range_v1\\\"" : "")\n'+token)
    save(p, s)
