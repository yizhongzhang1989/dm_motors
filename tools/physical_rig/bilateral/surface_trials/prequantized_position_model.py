"""Model-only mode33: same-packet prequantized report position for the spring.

This is a diagnostic oracle, not an available hardware measurement. Original
packet timestamps, raw guards, velocities and the native allocator are retained.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30),"Unselected assistance mode");',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==33),"Unselected assistance mode");')
    s=replace_once(s,'  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if(c["progress_assist_mode"].as<int>()==33) {
    const double k=s.stiffness;
    require((k==20. || k==500.) && !c["nearest_feedforward"].as<bool>() &&
      c["spring_high_frequency_ratio"].as<double>()==(k==20. ? 35./20. : .1) &&
      c["spring_transition_time"].as<double>()==.5 &&
      c["local_damping"].as<double>()==.65 && c["coupling_damping"].as<double>()==.3 &&
      c["zero_start_spring"].as<bool>(),"Unselected position-oracle settings");
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'  dm_motor::MotorSnapshot state{};',
        '  dm_motor::MotorSnapshot state{};\n  double prequantized_position{0};')
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30;',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==33;')
    assert s.count('progress_assist_mode!=30)')==2
    s=s.replace('progress_assist_mode!=30)','progress_assist_mode!=30 && progress_assist_mode!=33)')
    s=replace_once(s,'    FeedbackPairs pairs;', '''    FeedbackPairs pairs,oracle_pairs;
    std::array<std::optional<double>,2> oracle_initial_residual;''')
    s=replace_once(s,'    research_power_observer::open(argv[3], PHYSICS_HZ);', '''    std::ofstream oracle_samples,oracle_positions,oracle_spring;
    if(progress_assist_mode==33) {
      oracle_samples.open(std::string(argv[3])+".position-oracle-samples.csv");
      oracle_positions.open(std::string(argv[3])+".position-oracle-delivery.csv");
      oracle_spring.open(std::string(argv[3])+".position-oracle-spring.csv");
      if(!oracle_samples || !oracle_positions || !oracle_spring) {throw std::runtime_error("Cannot write position oracle evidence");}
      oracle_samples << std::setprecision(17)
        << "axis,sequence,sample_tick,receive_tick,delivery_tick,position,wire_position\\n";
      oracle_positions << std::setprecision(17)
        << "axis,sequence,receive_time,delivery_tick,raw_position,midpoint_velocity,estimated_position\\n";
      oracle_spring << std::setprecision(17)
        << "tick,common_time,raw_a,raw_b,estimated_a,estimated_b\\n";
    }
    research_power_observer::open(argv[3], PHYSICS_HZ);''')
    s=replace_once(s,'        pending.sampled_command = applied[cmd.axis];', '''        if(progress_assist_mode==33) {
          const auto report=motors[cmd.axis].feedback();
          const auto encoded=dm_motor::feedback_frame(pars[cmd.axis].motor.id,
            pars[cmd.axis].motor.master,report,pars[cmd.axis].motor.mapping);
          if(bytes(encoded)!=bytes(replies.front()) || motors[cmd.axis].time()!=now) {
            throw std::runtime_error("Position oracle must regenerate its exact original reply");
          }
          const auto decoded=dm_motor::decode_feedback(replies.front(),cmd.axis+1,0,pars[cmd.axis].motor.mapping);
          if(!decoded || !std::isfinite(report.p)) {throw std::runtime_error("Invalid position oracle report");}
          pending.prequantized_position=report.p;
          oracle_samples << cmd.axis+1 << ',' << cmd.sequence << ',' << k << ',' << received << ',' << delivery
            << ',' << report.p << ',' << decoded->p << '\\n';
        }
        pending.sampled_command = applied[cmd.axis];''')
    s=replace_once(s,'          pairs.push(f.axis, latest[f.axis]);', '''          pairs.push(f.axis, latest[f.axis]);
          if(progress_assist_mode==33) {
            auto selected=latest[f.axis];
            // The original runtime supplies the absolute turn count. Only the
            // quantization residual travels with the packet. Remove its first
            // value so the disabled origin / zero-start coordinate is unchanged.
            const double residual=f.prequantized_position-decoded->p;
            const double bin=2*limits[f.axis].mapping.p/65535.;
            if(residual < -1e-12 || residual > bin+1e-12) {throw std::runtime_error("Position oracle outside original code bin");}
            auto & initial=oracle_initial_residual[f.axis];
            if(!initial) {initial=residual;}
            selected.position += residual-*initial;
            oracle_pairs.push(f.axis,selected);
            const double midpoint=std::clamp(selected.velocity+limits[f.axis].mapping.v/4095.,
              -limits[f.axis].mapping.v,limits[f.axis].mapping.v);
            oracle_positions << f.axis+1 << ',' << f.sequence << ',' << selected.time << ',' << k
              << ',' << latest[f.axis].position << ',' << midpoint << ',' << selected.position << '\\n';
          }''')
    s=replace_once(s,"            controls << ',' << rejection_reason << '\\n';", '''            controls << ',' << rejection_reason << '\\n';
            if(synchronized && progress_assist_mode==33) {
              const auto selected=oracle_pairs.common_time_positions(now,
                number("synchronization_max_age",.02),number("synchronization_max_bracket_gap",.008));
              if(!selected || selected->time!=synchronized->time || selected->bracket_gap!=synchronized->bracket_gap ||
                selected->latest_age!=synchronized->latest_age) {
                throw std::runtime_error("Oracle spring requires unchanged accepted feedback timing");
              }
              oracle_spring << k << ',' << synchronized->time << ',' << synchronized->position[0]
                << ',' << synchronized->position[1] << ',' << selected->position[0] << ',' << selected->position[1] << '\\n';
              synchronized->position=selected->position;
            }''')
    s=replace_once(s,'          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"',
        '''          << (progress_assist_mode==33 ? ", \\"spring_position_oracle_prequantized\\": true, \\"oracle_hardware_candidate\\": false" : "")
          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"''')
    p.chmod(0o644);p.write_text(s)
