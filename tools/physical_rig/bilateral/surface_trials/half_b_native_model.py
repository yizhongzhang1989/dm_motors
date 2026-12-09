"""Offline K500 contrast: A native D1, B native D.5, reciprocal D.25.

Keep the baseline common-velocity force request by doubling B's velocity
reference. At equal-time unquantized DC this removes B's .5 local damping
and retains A's .5 local damping. It is not the symmetric B.5/D.25 setting,
and the nominal damping matrix does not prove delayed physical passivity.
No installed controller or ROS node is changed by this installer.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source/'include/dm_motor_bilateral_control/bilateral.hpp'
    s = replace_once(p.read_text(), '  bool research_margin_064{false};',
        '  bool research_half_b_native{false};  // Offline K500 contrast only.\n'
        '  bool research_margin_064{false};')
    s = replace_once(s, 'NativeGains native_gains(const Settings & settings);',
        '// Scalar accessor continues to describe A; B is explicit in the axis accessor.\n'
        'NativeGains native_gains(const Settings & settings);\n'
        'NativeGains native_gains_for_axis(const Settings & settings, size_t axis);')
    p.chmod(0o644); p.write_text(s)

    p = source/'src/bilateral.cpp'
    s = p.read_text()
    start = s.index('Output differential_output(')
    end = s.index('}  // namespace', start)
    part = replace_once(s[start:end], '  const auto gains = native_gains(settings);',
        '  const std::array<NativeGains,2> gains{{native_gains_for_axis(settings,0),\n'
        '    native_gains_for_axis(settings,1)}};')
    assert part.count('gains.kd') == 5
    part = part.replace('gains.kd','gains[i].kd')
    s = s[:start]+part+s[end:]
    s = replace_once(s,'void Settings::validate() const\n{',
        'void Settings::validate() const\n{\n'
        '  if (research_half_b_native && (control_mode != ControlMode::DifferentialTorque ||\n'
        '    coupling_mode != CouplingMode::Bilateral || stiffness != 500. ||\n'
        '    local_damping != .5 || coupling_damping != .25 || friction_compensation_enabled ||\n'
        '    nearest_feedforward || research_native_dc015 || research_t7_cp82d32_26 ||\n'
        '    extra_viscous[0] != 0. || extra_viscous[1] != 0.))\n'
        '  {throw std::invalid_argument("Offline half-B requires fixed K500/B.5/D.25 friction-off base");}\n')
    needle = '  return mapped_gains(settings);\n}'
    s = replace_once(s,needle,needle+'\n\n'
        'NativeGains native_gains_for_axis(const Settings & settings, size_t axis)\n{\n'
        '  if (axis>=2) throw std::invalid_argument("Bilateral axis must be 0 or 1");\n'
        '  auto gains=native_gains(settings);\n'
        '  if (settings.research_half_b_native && axis==1) gains.kd *= .5;\n'
        '  return gains;\n}')
    needle = '  if (settings.coupling_mode == CouplingMode::ALeadsB) {\n    result[0].v = ratio * latest_reference[0].velocity;\n  }'
    s = replace_once(s,needle,needle+'\n'
        '  if (settings.research_half_b_native) {\n'
        '    result[1].kd=native_gains_for_axis(settings,1).kd;\n'
        '    result[1].v *= 2.;  // Retain original common-velocity force coefficient.\n'
        '  }')
    p.chmod(0o644); p.write_text(s)

    p = source/'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(),
        'c["research_profile"].as<std::string>()=="surface_hf75_zero_tunable_v1",',
        '(c["research_profile"].as<std::string>()=="surface_hf75_zero_tunable_v1" ||\n'
        '    c["research_profile"].as<std::string>()=="offline_unloaded_K500_half_B_native_v1"),')
    p.chmod(0o644); p.write_text(s)
    p = source/'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(),
        '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;',
        '    Settings settings; settings.research_margin_064=ordinary_c26.enabled;\n'
        '    settings.research_half_b_native=ordinary_c26.enabled && c["research_profile"] &&\n'
        '      c["research_profile"].as<std::string>()=="offline_unloaded_K500_half_B_native_v1";')
    needle = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    # This summary keeps its legacy scalar while identifying both actual gains.
    assert s.count(needle) == 1
    s = s.replace(needle,
        '          << (settings.research_half_b_native ?\n'
        '            ", \\\"native_D_request_by_axis\\\": [1.0,0.5], \\\"native_D_scalar_axis\\\": \\\"A\\\", \\\"effective_DC_local_damping_by_axis\\\": [0.5,0.0]" : "")\n'+needle)
    p.chmod(0o644); p.write_text(s)
