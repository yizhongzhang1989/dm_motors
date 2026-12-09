"""Private mode15: A local B=.4, B local B=.65, reciprocal cross D=.3.

Install only on the copied mode14 model. Default-off parity is required.
Per-axis gains enter reference generation, native encoding and every torque
budget before publication. No ROS node or production controller is changed.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), '  bool research_cross_velocity_only{false};',
        '  bool research_cross_velocity_only{false};\n'
        '  bool research_asymmetric_cross_velocity{false};')
    s = replace_once(s, 'NativeGains native_gains(const Settings & settings);',
        '// Scalar accessor denotes axis A; use the axis accessor for asymmetric gains.\n'
        'NativeGains native_gains(const Settings & settings);\n'
        'NativeGains native_gains_for_axis(const Settings & settings, size_t axis);')
    s = replace_once(s, '  double gain_scale{0}, decoded_kp{0}, decoded_kd{0};',
        '  // Legacy scalar decoded gains retain the last-axis value.\n'
        '  double gain_scale{0}, decoded_kp{0}, decoded_kd{0};\n'
        '  std::array<double, 2> decoded_kp_by_axis{}, decoded_kd_by_axis{};')
    p.chmod(0o644); p.write_text(s)

    p = source / 'src/bilateral.cpp'
    s = p.read_text()
    start = s.index('Output differential_output(')
    end = s.index('}  // namespace', start)
    part = s[start:end]
    part = replace_once(part, '  const auto gains = native_gains(settings);',
        '  const std::array<NativeGains, 2> gains{{native_gains_for_axis(settings, 0),\n'
        '    native_gains_for_axis(settings, 1)}};')
    assert part.count('gains.kd') == 5
    part = part.replace('gains.kd', 'gains[i].kd')
    part = replace_once(part, '    out.decoded_kp = decoded.kp; out.decoded_kd = decoded.kd;',
        '    out.decoded_kp = decoded.kp; out.decoded_kd = decoded.kd;\n'
        '    out.decoded_kp_by_axis[i] = decoded.kp; out.decoded_kd_by_axis[i] = decoded.kd;')
    s = s[:start] + part + s[end:]
    s = replace_once(s, 'void Settings::validate() const\n{',
        'void Settings::validate() const\n{\n'
        '  if (research_asymmetric_cross_velocity && !research_cross_velocity_only) {\n'
        '    throw std::invalid_argument("Asymmetric damping requires the cross velocity path");\n'
        '  }')
    s = replace_once(s, 'gains.kd > dm_motor::max_kd || max_torque < 0)',
        'gains.kd + (research_asymmetric_cross_velocity ? .25 : 0.) > dm_motor::max_kd || max_torque < 0)')
    token = '  return mapped_gains(settings);\n}'
    s = replace_once(s, token, token + '\n\n'
        'NativeGains native_gains_for_axis(const Settings & settings, size_t axis)\n{\n'
        '  if (axis >= 2) {throw std::invalid_argument("Bilateral axis must be 0 or 1");}\n'
        '  auto gains = native_gains(settings);\n'
        '  if (settings.research_asymmetric_cross_velocity && axis == 1) {gains.kd += .25;}\n'
        '  return gains;\n}')
    token = '    result[1].v = settings.direction * peer_ratio * latest_reference[0].velocity;\n  }'
    s = replace_once(s, token, token + '\n'
        '  if (settings.research_asymmetric_cross_velocity) {\n'
        '    const auto b_gains = native_gains_for_axis(settings, 1);\n'
        '    result[1].kd = b_gains.kd;\n'
        '    result[1].v = settings.direction * (settings.coupling_damping / b_gains.kd) *\n'
        '      latest_reference[0].velocity;\n'
        '  }')
    s = replace_once(s, '    result.decoded_kp = decoded.kp; result.decoded_kd = decoded.kd;',
        '    result.decoded_kp = decoded.kp; result.decoded_kd = decoded.kd;\n'
        '    result.decoded_kp_by_axis[i] = decoded.kp; result.decoded_kd_by_axis[i] = decoded.kd;')
    p.chmod(0o644); p.write_text(s)

    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = p.read_text()
    assert s.count('c["progress_assist_mode"].as<int>()==14)') == 2
    s = s.replace('c["progress_assist_mode"].as<int>()==14)',
                  'c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==15)')
    token = '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);'
    s = replace_once(s, token,
        '  if(c["progress_assist_mode"].as<int>()==15) {\n'
        '    require(c["local_damping"].as<double>()==.4,"Asymmetric mode requires A B=.4 and B B=.65");\n'
        '  }\n' + token)
    p.chmod(0o644); p.write_text(s)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(),
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14;',
        '    settings.research_cross_velocity_only=c["progress_assist_mode"].as<int>()==14 || c["progress_assist_mode"].as<int>()==15;\n'
        '    settings.research_asymmetric_cross_velocity=c["progress_assist_mode"].as<int>()==15;')
    assert s.count('progress_assist_mode!=14)') == 2
    s = s.replace('progress_assist_mode!=14)', 'progress_assist_mode!=14 && progress_assist_mode!=15)')
    token = '          << ", \\\"nearest_feedforward\\\": false, \\\"full_pair_prepublication_gate\\\": 0.8"'
    s = replace_once(s, token,
        '          << (settings.research_asymmetric_cross_velocity ?\n'
        '            ", \\\"native_D_request_by_axis\\\": [0.7,0.95], \\\"local_damping_by_axis\\\": [0.4,0.65], \\\"scalar_native_D_axis\\\": \\\"A\\\"" : "")\n' + token)
    p.chmod(0o644); p.write_text(s)
