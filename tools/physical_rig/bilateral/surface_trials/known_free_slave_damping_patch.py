"""Fixed K20 known-free contrast: +.5 native damping on B, A unchanged.

Adapted from the historical K200 slave-native contrast. Its C-side failure is
retained; this integration has a different, known-free A cancellation law.
No hardware configuration is changed by importing this module.
"""
def replace_once(text,before,after):
    assert text.count(before)==1,before
    return text.replace(before,after)

def stage_header(text):
    text=replace_once(text,'struct Settings\n{','struct Settings\n{\n  bool research_free_slave_damping{false};')
    return replace_once(text,'NativeGains native_gains(const Settings & settings);',
        'NativeGains native_gains(const Settings & settings);\nNativeGains native_gains_for_axis(const Settings & settings, size_t axis);')

def stage_core(text):
    start=text.index('Output differential_output(');end=text.index('}  // namespace',start);part=text[start:end]
    part=replace_once(part,'  const auto gains = native_gains(settings);',
        '  const std::array<NativeGains,2> gains{{native_gains_for_axis(settings,0),native_gains_for_axis(settings,1)}};')
    assert part.count('gains.kd')==5,part.count('gains.kd')
    part=part.replace('gains.kd','gains[i].kd');text=text[:start]+part+text[end:]
    text=replace_once(text,'void Settings::validate() const\n{',
        'void Settings::validate() const\n{\n'
        '  if(research_free_slave_damping && (control_mode!=ControlMode::DifferentialTorque ||\n'
        '    coupling_mode!=CouplingMode::Bilateral || stiffness!=20. || local_damping!=.5 || coupling_damping!=.25 ||\n'
        '    !research_known_free_tunable || !research_native_lowpass || !research_margin_064 ||\n'
        '    friction_compensation_enabled || extra_viscous!=std::array<double,2>{{0.,0.}} || max_torque!=0.))\n'
        '    throw std::invalid_argument("Extra B damping requires fixed known-free K20/B.5/D.25");')
    text=replace_once(text,'gains.kd > dm_motor::max_kd || max_torque < 0)',
        'gains.kd + (research_free_slave_damping ? .5 : 0.) > dm_motor::max_kd || max_torque < 0)')
    token='  return mapped_gains(settings);\n}'
    text=replace_once(text,token,token+'\n\nNativeGains native_gains_for_axis(const Settings & settings, size_t axis)\n{\n'
        '  if(axis>=2)throw std::invalid_argument("Invalid bilateral axis");\n'
        '  auto gains=native_gains(settings);\n'
        '  if(settings.research_free_slave_damping && axis==1)gains.kd+=.5;\n'
        '  return gains;\n}')
    token='    result[0].v = ratio * latest_reference[0].velocity;\n  }'
    return replace_once(text,token,token+'\n'
        '  if(settings.research_free_slave_damping) {\n'
        '    const auto b=native_gains_for_axis(settings,1);\n'
        '    result[1].kd=b.kd;\n'
        '    result[1].v=settings.direction*(2*settings.coupling_damping/b.kd)*common_velocity;\n'
        '  }')
