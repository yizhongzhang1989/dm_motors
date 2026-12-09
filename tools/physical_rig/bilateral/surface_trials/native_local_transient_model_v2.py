"""Install one explicitly selected K20 model-only native/host damping contrast."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    rig = source / 'probe/three_motor_rig'
    (rig / 'native_local_transient_reference.hpp').write_bytes(
        Path(__file__).with_name('native_local_transient_reference.hpp').read_bytes())
    path = source / 'include/dm_motor_bilateral_control/bilateral.hpp'
    text = replace_once(path.read_text(), 'struct Settings\n{',
        'struct Settings\n{\n  bool research_native_transient{false};  // Fixed model-only K20 contrast.\n')
    path.chmod(0o644); path.write_text(text)
    path = source / 'src/bilateral.cpp'
    text = replace_once(path.read_text(),
        'return {0, 2 * settings.coupling_damping + settings.local_damping};',
        'return {0, 2 * settings.coupling_damping + settings.local_damping +\n'
        '        (settings.research_native_transient ? .1 : 0.)};')
    text = replace_once(text, 'void Settings::validate() const\n{',
        'void Settings::validate() const\n{\n'
        '  if (research_native_transient && (control_mode != ControlMode::DifferentialTorque ||\n'
        '    coupling_mode != CouplingMode::Bilateral || stiffness != 20. ||\n'
        '    local_damping != .5 || coupling_damping != .25 || !research_margin_064 ||\n'
        '    friction_compensation_enabled || nearest_feedforward || max_torque != 0. ||\n'
        '    extra_viscous != std::array<double,2>{{0.,0.}}))\n'
        '  {throw std::invalid_argument("Native transient contrast requires fixed K20/B.5/D.25 no-assist base");}\n')
    path.chmod(0o644); path.write_text(text)
    path = rig / 'ordinary_k20_cp82d32_26_profile.hpp'
    text = replace_once(path.read_text(), '  auto restored=YAML::Clone(c);',
        '  if (c["native_local_transient_damping"]) {\n'
        '    require(c["native_local_transient_damping"].IsScalar(), "Transient selector must be scalar");\n'
        '    const bool enabled=c["native_local_transient_damping"].as<bool>();\n'
        '    require(!enabled || (range && s.stiffness==20. &&\n'
        '      c["local_damping"].as<double>()==.5 && c["coupling_damping"].as<double>()==.25 &&\n'
        '      (!c["diagnostic_finite_slave_assist"] || !c["diagnostic_finite_slave_assist"].as<bool>())),\n'
        '      "Transient contrast requires fixed range K20 without finite assist");\n'
        '  }\n  auto restored=YAML::Clone(c); restored.remove("native_local_transient_damping");')
    text = replace_once(text,
        'native_gains(s).kd==2*s.coupling_damping+s.local_damping,"Ordinary native gains changed"',
        'native_gains(s).kd==2*s.coupling_damping+s.local_damping+(s.research_native_transient ? .1 : 0.),"Selected native gains changed"')
    path.chmod(0o644); path.write_text(text)
    path = rig / 'fixture.cpp'
    text = '#include "native_local_transient_reference.hpp"\n' + path.read_text()
    text = replace_once(text, '    surface_research::SlaveProgressHold slave_progress_hold;',
        '    surface_research::SlaveProgressHold slave_progress_hold;\n'
        '    const bool native_transient=c["native_local_transient_damping"] && c["native_local_transient_damping"].as<bool>();\n'
        '    std::array<surface_research::NativeLocalTransientReference,2> transient_reference;')
    text = replace_once(text, '    settings.local_damping = number("local_damping", .005);',
        '    settings.local_damping = number("local_damping", .005);\n'
        '    settings.research_native_transient=native_transient;')
    text = replace_once(text, '    std::ofstream finite_assist_trace;',
        '    std::ofstream transient_trace;\n'
        '    if (native_transient) {\n'
        '      transient_trace.open(std::string(argv[3])+".native-transient.csv");\n'
        '      if (!transient_trace) throw std::runtime_error("Cannot write transient trace");\n'
        '      transient_trace<<std::setprecision(17)<<"tick,time_a,time_b,raw_va,raw_vb,lp_va,lp_vb,extra_ff_a,extra_ff_b,kd_request\\n";\n'
        '    }\n    std::ofstream finite_assist_trace;')
    text = replace_once(text, '      spring_response.reset();  // Production STOP retires internal spring state.',
        '      for (auto & filter : transient_reference) filter.reset();\n'
        '      spring_response.reset();  // Production STOP retires internal spring state.')
    text = replace_once(text, '            for (size_t i = 0; i < 2; ++i) {desired[i].t = friction[i];}\n            spring_raw =',
        '            for (size_t i = 0; i < 2; ++i) {desired[i].t = friction[i];}\n'
        '            if (native_transient) {\n'
        '              std::array<double,2> extra{};\n'
        '              for (size_t i=0;i<2;++i) {\n'
        '                const double centered=std::clamp(control_samples[i].velocity +\n'
        '                  limits[i].direction*limits[i].mapping.v/4095., -limits[i].mapping.v, limits[i].mapping.v);\n'
        '                extra[i]=transient_reference[i].update(control_samples[i].time, centered);\n'
        '                desired[i].t+=extra[i];\n'
        '              }\n'
        '              transient_trace<<k<<\',\'<<control_samples[0].time<<\',\'<<control_samples[1].time<<\',\'\n'
        '                <<control_samples[0].velocity<<\',\'<<control_samples[1].velocity<<\',\'\n'
        '                <<transient_reference[0].filtered_velocity()<<\',\'<<transient_reference[1].filtered_velocity()<<\',\'\n'
        '                <<extra[0]<<\',\'<<extra[1]<<\',\'<<native_gains(settings).kd<<\'\\n\';\n'
        '              if (!transient_trace) throw std::runtime_error("Transient trace failed");\n'
        '            }\n            spring_raw =')
    # Existing native_D_request reports the actual selected gain; the local
    # damping field remains the requested low-frequency value, not native D.
    path.chmod(0o644); path.write_text(text)
