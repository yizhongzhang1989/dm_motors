"""One model-only K200 contrast: retain A and add .5 local native damping to B.

B's velocity reference is rescaled so its nominal common-velocity coupling
term stays unchanged. All per-axis budgets and native encoding use B's gain.
This changes dynamics and B drag; it is not a hardware or passivity approval.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), 'struct Settings\n{',
                     'struct Settings\n{\n  bool research_slave_native_damping{false};')
    s = replace_once(s, 'NativeGains native_gains(const Settings & settings);',
                     'NativeGains native_gains(const Settings & settings);\n'
                     'NativeGains native_gains_for_axis(const Settings & settings, size_t axis);')
    p.chmod(0o644); p.write_text(s)
    p = source / 'src/bilateral.cpp'
    s = p.read_text(); start = s.index('Output differential_output(')
    end = s.index('}  // namespace', start); part = s[start:end]
    part = replace_once(part, '  const auto gains = native_gains(settings);',
                        '  const std::array<NativeGains,2> gains{{native_gains_for_axis(settings,0),\n'
                        '    native_gains_for_axis(settings,1)}};')
    assert part.count('gains.kd') == 5
    part = part.replace('gains.kd', 'gains[i].kd'); s = s[:start]+part+s[end:]
    s = replace_once(s, 'void Settings::validate() const\n{',
                    'void Settings::validate() const\n{\n'
                    '  if (research_slave_native_damping && (control_mode != ControlMode::DifferentialTorque ||\n'
                    '    coupling_mode != CouplingMode::Bilateral || stiffness != 200. ||\n'
                    '    local_damping != .5 || coupling_damping != .25 || !research_margin_064 ||\n'
                    '    nearest_feedforward || friction_compensation_enabled ||\n'
                    '    extra_viscous != std::array<double,2>{{0.,0.}}))\n'
                    '  {throw std::invalid_argument("B native damping contrast requires selected K200/B.5/D.25 host spring without assist");}')
    s = replace_once(s, 'gains.kd > dm_motor::max_kd || max_torque < 0)',
                    'gains.kd + (research_slave_native_damping ? .5 : 0.) > dm_motor::max_kd || max_torque < 0)')
    token = '  return mapped_gains(settings);\n}'
    s = replace_once(s, token, token+'\n\n'
                    'NativeGains native_gains_for_axis(const Settings & settings, size_t axis)\n{\n'
                    '  if (axis >= 2) {throw std::invalid_argument("Invalid bilateral axis");}\n'
                    '  auto gains=native_gains(settings);\n'
                    '  if (settings.research_slave_native_damping && axis==1) {gains.kd+=.5;}\n'
                    '  return gains;\n}')
    token = '    result[0].v = ratio * latest_reference[0].velocity;\n  }'
    s = replace_once(s, token, token+'\n'
                    '  if (settings.research_slave_native_damping) {\n'
                    '    const auto b=native_gains_for_axis(settings,1);\n'
                    '    result[1].kd=b.kd;\n'
                    '    result[1].v=settings.direction*(2*settings.coupling_damping/b.kd)*common_velocity;\n'
                    '  }')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);',
                    '  if (c["slave_native_damping"]) {\n'
                    '    require(c["slave_native_damping"].IsScalar() && c["slave_native_damping"].as<bool>() &&\n'
                    '      s.contact_input && c["stiffness"].as<double>()==200. &&\n'
                    '      c["local_damping"].as<double>()==.5 && c["coupling_damping"].as<double>()==.25 &&\n'
                    '      c["spring_high_frequency_ratio"].as<double>()==.225 &&\n'
                    '      c["spring_transition_time"].as<double>()==.5,"Exact B native damping contrast required");\n'
                    '  }\n  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);')
    s = replace_once(s, '  auto restored=YAML::Clone(c);',
                    '  auto restored=YAML::Clone(c); restored.remove("slave_native_damping");')
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;',
                    '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;\n'
                    '    settings.research_slave_native_damping=c["slave_native_damping"] ? c["slave_native_damping"].as<bool>() : false;')
    # Existing scalar summary denotes A. The independent raw audit must check both axes.
    token = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    s = replace_once(s, token,
                    '          << (settings.research_slave_native_damping ? ", \\\"native_D_request_by_axis\\\": [1,1.5], \\\"local_damping_by_axis\\\": [0.5,1.0]" : "")\n'+token)
    p.chmod(0o644); p.write_text(s)
