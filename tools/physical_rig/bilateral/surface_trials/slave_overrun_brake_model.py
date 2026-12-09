"""One fixed model-only B overrun brake, on the unchanged K200/HF45 baseline.

Native gains stay 1/1. Extra B feedforward is bounded at .1 Nm and uses
latest delivered mid-bin velocities with a one-code deadband. It enters all
existing budgets and encoding. No runtime, production source or plan changes.
"""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source = Path(source)
    helper = source / 'include/dm_motor_bilateral_control/slave_overrun_brake.hpp'
    assert not helper.exists()
    helper.parent.chmod(0o755)
    shutil.copy2(Path(__file__).with_name('slave_overrun_brake.hpp'), helper)
    p = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), 'struct Settings\n{',
                    'struct Settings\n{\n  bool research_slave_overrun_brake{false};')
    s = replace_once(s, 'struct Output\n{',
                    'struct Output\n{\n  double slave_overrun_brake_torque{0};')
    p.chmod(0o644); p.write_text(s)
    p = source / 'src/bilateral.cpp'
    s = replace_once(p.read_text(), '#include <algorithm>',
                    '#include <algorithm>\n#include "dm_motor_bilateral_control/slave_overrun_brake.hpp"')
    s = replace_once(s, 'void Settings::validate() const\n{',
                    'void Settings::validate() const\n{\n'
                    '  if (research_slave_overrun_brake && (control_mode != ControlMode::DifferentialTorque ||\n'
                    '    coupling_mode != CouplingMode::Bilateral || stiffness != 200. ||\n'
                    '    local_damping != .5 || coupling_damping != .25 || !research_margin_064 ||\n'
                    '    nearest_feedforward || friction_compensation_enabled ||\n'
                    '    extra_viscous != std::array<double,2>{{0.,0.}}))\n'
                    '  {throw std::invalid_argument("Overrun brake requires selected K200/B.5/D.25 without assist");}')
    start = s.index('Output differential_output(')
    end = s.index('}  // namespace', start)
    part = s[start:end]
    part = replace_once(part, '  Output out;\n',
                        '  Output out;\n'
                        '  if (settings.research_slave_overrun_brake) {\n'
                        '    for (size_t i=0;i<2;++i) {limits[i].validate();finite_sample(latest[i]);}\n'
                        '    const double va=latest[0].velocity+limits[0].direction*limits[0].mapping.v/4095.;\n'
                        '    const double vb=latest[1].velocity+limits[1].direction*limits[1].mapping.v/4095.;\n'
                        '    out.slave_overrun_brake_torque=recovery_scale*slave_overrun_brake(va,vb,\n'
                        '      settings.direction,2*std::max(limits[0].mapping.v,limits[1].mapping.v)/4095.);\n'
                        '  }\n')
    token = '    feedforward[i] = out.friction_torque[i] + out.disturbance_torque[i];'
    part = replace_once(part, token, token+'\n'
                        '    if (settings.research_slave_overrun_brake && i==1) {\n'
                        '      feedforward[i]+=out.slave_overrun_brake_torque;\n'
                        '    }')
    token = '      desired[i].t + disturbance[i];'
    part = replace_once(part, token, token+'\n'
                        '    if (settings.research_slave_overrun_brake && i==1) {\n'
                        '      out.raw_torque[i]+=slave_overrun_brake(\n'
                        '        latest[0].velocity+limits[0].direction*limits[0].mapping.v/4095.,\n'
                        '        latest[1].velocity+limits[1].direction*limits[1].mapping.v/4095.,\n'
                        '        settings.direction,2*std::max(limits[0].mapping.v,limits[1].mapping.v)/4095.);\n'
                        '    }')
    s = s[:start]+part+s[end:]
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
                    '  if (c["slave_overrun_brake"]) {\n'
                    '    require(c["slave_overrun_brake"].IsScalar() && c["slave_overrun_brake"].as<bool>() &&\n'
                    '      s.contact_input && c["stiffness"].as<double>()==200. &&\n'
                    '      c["local_damping"].as<double>()==.5 && c["coupling_damping"].as<double>()==.25 &&\n'
                    '      c["spring_high_frequency_ratio"].as<double>()==.225 &&\n'
                    '      c["spring_transition_time"].as<double>()==.5,"Exact overrun brake contrast required");\n'
                    '  }\n  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    s = replace_once(s, '  auto restored=YAML::Clone(c);',
                    '  auto restored=YAML::Clone(c); restored.remove("slave_overrun_brake");')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;',
                    '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;\n'
                    '    settings.research_slave_overrun_brake=c["slave_overrun_brake"] ? c["slave_overrun_brake"].as<bool>() : false;')
    token = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    s = replace_once(s, token,
                    '          << (settings.research_slave_overrun_brake ? ", \\\"slave_overrun_brake\\\": true, \\\"brake_coefficient\\\": 0.5, \\\"brake_cap\\\": 0.1, \\\"brake_deadband_codes\\\": 1" : "")\n'+token)
    p.chmod(0o644); p.write_text(s)
