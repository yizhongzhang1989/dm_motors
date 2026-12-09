"""One fixed reciprocal FF contrast on frozen brake-scale source; offline only."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source = Path(source)
    helper = source / 'include/dm_motor_bilateral_control/pair_relative_brake.hpp'
    assert not helper.exists()
    helper.parent.chmod(0o755)
    shutil.copy2(Path(__file__).with_name('pair_relative_brake.hpp'), helper)
    p = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), 'struct Settings\n{',
                     'struct Settings\n{\n  bool research_pair_relative_brake{false};')
    s = replace_once(s, 'struct Output\n{',
                     'struct Output\n{\n  std::array<double,2> pair_relative_brake_torque{};')
    p.chmod(0o644); p.write_text(s)
    p = source / 'src/bilateral.cpp'
    s = replace_once(p.read_text(), '#include <algorithm>',
                     '#include <algorithm>\n#include "dm_motor_bilateral_control/pair_relative_brake.hpp"')
    s = replace_once(s, 'void Settings::validate() const\n{',
                     'void Settings::validate() const\n{\n'
                     '  if (research_pair_relative_brake && (control_mode != ControlMode::DifferentialTorque ||\n'
                     '    coupling_mode != CouplingMode::Bilateral || research_slave_overrun_brake ||\n'
                     '    stiffness < 20. || stiffness > 1000. || !research_margin_064 ||\n'
                     '    local_damping < .25 || local_damping > 1.5 || coupling_damping < 0. || coupling_damping > .35 ||\n'
                     '    nearest_feedforward || friction_compensation_enabled ||\n'
                     '    extra_viscous != std::array<double,2>{{0.,0.}}))\n'
                     '  {throw std::invalid_argument("Pair brake requires isolated range/B/D without other assistance");}')
    start = s.index('Output differential_output(')
    end = s.index('}  // namespace', start)
    part = s[start:end]
    part = replace_once(part, '  Output out;\n',
                        '  Output out;\n  std::array<double,2> raw_pair_brake{};\n'
                        '  if (settings.research_pair_relative_brake) {\n'
                        '    for (size_t i=0;i<2;++i) {limits[i].validate();finite_sample(latest[i]);}\n'
                        '    raw_pair_brake=pair_relative_brake(\n'
                        '      latest[0].velocity+limits[0].direction*limits[0].mapping.v/4095.,\n'
                        '      latest[1].velocity+limits[1].direction*limits[1].mapping.v/4095.,\n'
                        '      settings.direction,2*std::max(limits[0].mapping.v,limits[1].mapping.v)/4095.);\n'
                        '    for (size_t i=0;i<2;++i) {out.pair_relative_brake_torque[i]=recovery_scale*raw_pair_brake[i];}\n'
                        '  }\n')
    token = '    feedforward[i] = out.friction_torque[i] + out.disturbance_torque[i];'
    part = replace_once(part, token, token+'\n'
                        '    if (settings.research_pair_relative_brake) {feedforward[i]+=out.pair_relative_brake_torque[i];}')
    token = '      desired[i].t + disturbance[i];'
    part = replace_once(part, token, token+'\n'
                        '    if (settings.research_pair_relative_brake) {out.raw_torque[i]+=raw_pair_brake[i];}')
    s = s[:start]+part+s[end:]
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  if (c["slave_overrun_scale"]) {',
                     '  if (c["pair_relative_brake"]) {\n'
                     '    require(c["pair_relative_brake"].IsScalar() && c["pair_relative_brake"].as<bool>() &&\n'
                     '      !c["slave_overrun_brake"] && !c["slave_overrun_scale"] &&\n'
                     '      s.contact_input && c["stiffness"].as<double>()==200. &&\n'
                     '      c["local_damping"].as<double>()==.5 && c["coupling_damping"].as<double>()==.25 &&\n'
                     '      c["spring_high_frequency_ratio"].as<double>()==.225 &&\n'
                     '      c["spring_transition_time"].as<double>()==.5,"Exact reciprocal-brake contrast required");\n'
                     '  }\n  if (c["slave_overrun_scale"]) {')
    s = replace_once(s, 'restored.remove("slave_overrun_scale");',
                     'restored.remove("slave_overrun_scale"); restored.remove("pair_relative_brake");')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    token = '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;'
    s = replace_once(p.read_text(), token, token+'\n'
                     '    settings.research_pair_relative_brake=c["pair_relative_brake"] ? c["pair_relative_brake"].as<bool>() : false;')
    token = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    s = replace_once(s, token,
                     '          << (settings.research_pair_relative_brake ? ", \\\"pair_relative_brake\\\": true, \\\"pair_brake_coefficient\\\": 1.0, \\\"pair_brake_cap\\\": 0.2, \\\"pair_brake_deadband_codes\\\": 1" : "")\n'+token)
    p.chmod(0o644); p.write_text(s)
