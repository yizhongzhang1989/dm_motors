"""Private oracle mode29: remove only peer feedback-velocity wire quantization.

The device's existing filtered/delayed feedback() is captured at packet creation,
travels with that exact packet, and becomes visible at application delivery.
Safety feedback and native damping still use the original encoded packets.
This signal is not available to a hardware controller; no hardware admission.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    token='c["progress_assist_mode"].as<int>()==25)';assert s.count(token)==4
    s=s.replace(token,'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==29)')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'  dm_motor::MotorSnapshot state{};',
        '  dm_motor::MotorSnapshot state{};\n  double prequantized_velocity{0};')
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==25;',
        'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==29;')
    assert s.count('progress_assist_mode!=25)')==2
    s=s.replace('progress_assist_mode!=25)','progress_assist_mode!=25 && progress_assist_mode!=29)')
    s=replace_once(s,'    std::array<PeerVelocityFilter, 2> filters;',
        '    std::array<PeerVelocityFilter, 2> filters;\n'
        '    std::array<double, 3> prequantized_velocity{};')
    s=replace_once(s,'    research_power_observer::open(argv[3], PHYSICS_HZ);',
        '''    research_power_observer::open(argv[3], PHYSICS_HZ);
    std::ofstream oracle_samples,oracle_controls;
    if (progress_assist_mode==29) {
      oracle_samples.open(std::string(argv[3])+".oracle-samples.csv");
      oracle_controls.open(std::string(argv[3])+".oracle-controls.csv");
      if (!oracle_samples || !oracle_controls) {throw std::runtime_error("Cannot open oracle observers");}
      oracle_samples<<std::setprecision(17)<<"axis,sequence,sample_tick,receive_tick,delivery_tick,velocity,wire_velocity\\n";
      oracle_controls<<std::setprecision(17)<<"tick,axis,sequence,receive_time,velocity,midpoint_velocity,filtered_velocity\\n";
    }''')
    s=replace_once(s,'        pending.sampled_command = applied[cmd.axis];',
        '''        if (progress_assist_mode==29) {
          // receive() has already emitted its response at now; feedback() is a
          // read-only view of the same filtered/delayed reporting state.
          const auto report=motors[cmd.axis].feedback();
          const auto encoded=dm_motor::feedback_frame(pars[cmd.axis].motor.id,
            pars[cmd.axis].motor.master,report,pars[cmd.axis].motor.mapping);
          if (bytes(encoded)!=bytes(replies.front()) || motors[cmd.axis].time()!=now) {
            throw std::runtime_error("Oracle sample does not regenerate its exact wire response");
          }
          pending.prequantized_velocity=report.v;
          const auto decoded=dm_motor::decode_feedback(replies.front(),cmd.axis+1,0,pars[cmd.axis].motor.mapping);
          if (!decoded || !std::isfinite(report.v)) {throw std::runtime_error("Invalid oracle report");}
          oracle_samples<<cmd.axis+1<<','<<cmd.sequence<<','<<k<<','<<received<<','<<delivery<<','
            <<report.v<<','<<decoded->v<<'\\n';
          if (!oracle_samples) {throw std::runtime_error("Oracle sample observer write failure");}
        }
        pending.sampled_command = applied[cmd.axis];''')
    s=replace_once(s,'        native_position[f.axis] = decoded->p;',
        '        prequantized_velocity[f.axis] = f.prequantized_velocity;\n'
        '        native_position[f.axis] = decoded->p;')
    s=replace_once(s,'              filtered[i] = filters[i].update(midpoint, latest[i].time);',
        '''              const double reference_velocity=progress_assist_mode==29 ? prequantized_velocity[i] : midpoint;
              filtered[i] = filters[i].update(reference_velocity, latest[i].time);
              if (progress_assist_mode==29) {
                oracle_controls<<k<<','<<i+1<<','<<latest[i].sequence<<','<<latest[i].time<<','
                  <<reference_velocity<<','<<midpoint<<','<<filtered[i]<<'\\n';
                if (!oracle_controls) {throw std::runtime_error("Oracle control observer write failure");}
              }''')
    token='          << ((progress_assist_mode==23 || progress_assist_mode==25) ?'
    s=replace_once(s,token,
        '          << (progress_assist_mode==29 ? ", \\\"peer_velocity_oracle_prequantized\\\": true, \\\"oracle_hardware_candidate\\\": false" : "")\n'+token)
    p.chmod(0o644);p.write_text(s)
