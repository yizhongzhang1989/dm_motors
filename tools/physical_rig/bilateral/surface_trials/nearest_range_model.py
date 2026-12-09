"""Private mode31: existing nearest-FF codec at fixed K20/K500 cross settings.

No controller arithmetic change: a narrow additional selection permits the
existing half-native-bin final rounding. All copied parent modes stay unchanged.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source=Path(source);rig=source/'probe/three_motor_rig'
    p=source/'include/dm_motor_bilateral_control/bilateral.hpp';s=p.read_text()
    s=replace_once(s,'  bool research_cross_velocity_only{false};','  bool research_cross_velocity_only{false};\n  bool research_range_nearest{false};')
    p.chmod(0o644);p.write_text(s)
    p=source/'src/bilateral.cpp';s=p.read_text()
    s=replace_once(s,'  if (nearest_feedforward && (control_mode != ControlMode::DifferentialTorque ||', '''  if (research_range_nearest && (!nearest_feedforward || !research_cross_velocity_only ||
    control_mode != ControlMode::DifferentialTorque || coupling_mode != CouplingMode::Bilateral ||
    (stiffness != 20. && stiffness != 500.) || coupling_damping != .3 || local_damping != .65 ||
    max_torque != 0. || friction_compensation_enabled || friction_compensation_fraction != 0. ||
    extra_viscous[0] != 0. || extra_viscous[1] != 0. || extra_viscous_velocity_limit != 0. ||
    research_native_dc015 || research_t7_cp82d32_26))
  {throw std::invalid_argument("Fixed range-nearest requires K20/500 B.65/D.3 and no assistance");}
  if (nearest_feedforward && !research_range_nearest && (control_mode != ControlMode::DifferentialTorque ||''')
    p.chmod(0o644);p.write_text(s)
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'!c["nearest_feedforward"].as<bool>() && c["spring_high_frequency_ratio"]',
        '(c["nearest_feedforward"].as<bool>() == (c["progress_assist_mode"].as<int>()==31)) && c["spring_high_frequency_ratio"]')
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30),"Unselected assistance mode");',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==31),"Unselected assistance mode");')
    s=replace_once(s,'  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if(c["progress_assist_mode"].as<int>()==31) {
    const double k=s.stiffness;
    require((k==20. || k==500.) && c["nearest_feedforward"].as<bool>() &&
      c["spring_high_frequency_ratio"].as<double>()==(k==20. ? 35./20. : 50./500.) &&
      c["spring_transition_time"].as<double>()==.5 &&
      c["local_damping"].as<double>()==.65 && c["coupling_damping"].as<double>()==.3 &&
      c["zero_start_spring"].as<bool>(),"Unselected range nearest-FF settings");
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    s=replace_once(s,'    !s.nearest_feedforward && !s.research_native_dc015',
        '    (!s.nearest_feedforward || s.research_range_nearest) && !s.research_native_dc015')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30;',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==31;\n    settings.research_range_nearest=c["progress_assist_mode"].as<int>()==31;')
    assert s.count('progress_assist_mode!=30)')==2
    s=s.replace('progress_assist_mode!=30)','progress_assist_mode!=30 && progress_assist_mode!=31)')
    s=replace_once(s,'    research_power_observer::open(argv[3], PHYSICS_HZ);', '''    std::ofstream nearest_log;
    if(settings.research_range_nearest) {
      nearest_log.open(std::string(argv[3])+".nearest-ff.csv");
      if(!nearest_log) {throw std::runtime_error("Cannot write nearest FF evidence");}
      nearest_log << std::setprecision(17)
        << "tick,axis,native_direction,desired_v,reported_v,spring,quantization,unshifted_ff,shifted_ff,encoded_v,encoded_kd,encoded_ff,estimated_torque\\n";
    }
    research_power_observer::open(argv[3], PHYSICS_HZ);''')
    needle='''              if (finite_probe) {
                // Additional offline admission gate'''
    replacement='''              if(settings.research_range_nearest) {
                for(size_t i=0;i<2;++i) {
                  const auto & o=result.output;
                  const auto decoded=dm_motor::decode_mit(bench_control::wire(i+1,o.targets[i],limits[i]),limits[i].mapping);
                  const double unshifted=o.friction_torque[i]+o.disturbance_torque[i]+o.quantization_torque[i]+o.coupling_torque[i];
                  nearest_log << k << ',' << i+1 << ',' << limits[i].direction << ',' << desired[i].v
                    << ',' << control_samples[i].velocity << ',' << o.coupling_torque[i] << ',' << o.quantization_torque[i]
                    << ',' << unshifted << ',' << o.targets[i].t << ',' << decoded.v << ',' << decoded.kd
                    << ',' << decoded.t << ',' << o.estimated_torque[i] << '\\n';
                }
              }
              if (finite_probe) {
                // Additional offline admission gate'''
    s=replace_once(s,needle,replacement)
    s=replace_once(s,'<< ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"',
        '<< ", \\"nearest_feedforward\\": " << (settings.nearest_feedforward ? "true" : "false") << ", \\"full_pair_prepublication_gate\\": 0.8"')
    p.chmod(0o644);p.write_text(s)
