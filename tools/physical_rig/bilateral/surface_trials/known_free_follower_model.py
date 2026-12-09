"""One fixed, offline known-free follower contrast on the frozen own-LP model.

No production/hardware selector. Complete contact targets are unchanged; this
first nonlinear screen is K20 unloaded only, and cannot qualify the full goal.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig = Path(source)/'probe/three_motor_rig'
    (rig/'known_free_follower.hpp').write_bytes(
        Path(__file__).with_name('known_free_follower.hpp').read_bytes())
    path = rig/'ordinary_k20_cp82d32_26_profile.hpp'
    text = replace_once(path.read_text(), '  auto restored=YAML::Clone(c);', '''  if (c["known_free_follower_mode"]) {
    require(c["known_free_follower_mode"].IsScalar(), "Known-free mode must be an integer");
    const int mode=c["known_free_follower_mode"].as<int>();
    require(mode>=0 && mode<=2, "Known-free modes are off / no integral / fixed PI only");
    require(mode==0 || (range && s.stiffness==20. && !s.contact_input &&
      c["native_local_lowpass_damping"].as<bool>() &&
      c["local_damping"].as<double>()==.5 && c["coupling_damping"].as<double>()==.25 &&
      !c["diagnostic_finite_slave_assist"].as<bool>()),
      "First known-free nonlinear screen is K20 ownLP unloaded, no other assistance");
  }
  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode");''')
    path.chmod(0o644); path.write_text(text)
    path = rig/'fixture.cpp'
    text = '#include "known_free_follower.hpp"\n' + path.read_text()
    text = replace_once(text, '    surface_research::SlaveProgressHold slave_progress_hold;',
        '''    surface_research::SlaveProgressHold slave_progress_hold;
    const int known_free_mode=c["known_free_follower_mode"] ? c["known_free_follower_mode"].as<int>() : 0;
    surface_research::KnownFreeFollower known_free_follower(
      c["lower_candidate"].as<double>(), c["upper_candidate"].as<double>(), known_free_mode==2);''')
    text = replace_once(text, '    std::ofstream finite_assist_trace;', '''    std::ofstream known_free_trace;
    if (known_free_mode) {
      known_free_trace.open(std::string(argv[3])+".known-free.csv");
      if (!known_free_trace) throw std::runtime_error("Cannot write known-free trace");
      known_free_trace<<std::setprecision(17)
        <<"tick,time,qa,qb,oa,ob,va,vb,base_spring_a,base_spring_b,contact_weight,error,integral,free_spring_b,extra_ff_a,extra_ff_b,extra_va,base_ff_a,base_ff_b,full_ff_a,full_ff_b\\n";
    }
    std::ofstream finite_assist_trace;''')
    text = replace_once(text, '      slave_progress_hold.reset();',
        '      slave_progress_hold.reset(); known_free_follower.reset();')
    anchor = '''              if (finite_slave_assist) {
                const auto base=result.output;'''
    text = replace_once(text, anchor, '''              if (known_free_mode) {
                const auto base=result.output;
                const auto step=known_free_follower.update(synchronized->time,
                  synchronized->position,origins,filtered,base.coupling_torque,
                  native_gains(settings).kd,settings.coupling_damping,settings.direction);
                desired[0].v+=step.extra_velocity_a;
                for (std::size_t i=0;i<2;++i) desired[i].t+=step.extra_ff[i];
                result.output=symmetric_targets(desired,control_samples,limits,settings,1,
                  ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);
                known_free_trace<<k<<','<<synchronized->time<<','
                  <<synchronized->position[0]<<','<<synchronized->position[1]<<','
                  <<origins[0]<<','<<origins[1]<<','<<filtered[0]<<','<<filtered[1]<<','
                  <<base.coupling_torque[0]<<','<<base.coupling_torque[1]<<','
                  <<step.contact_weight<<','<<step.error<<','<<step.integral<<','
                  <<step.free_spring_b<<','<<step.extra_ff[0]<<','<<step.extra_ff[1]<<','
                  <<step.extra_velocity_a<<','<<base.targets[0].t<<','<<base.targets[1].t<<','
                  <<result.output.targets[0].t<<','<<result.output.targets[1].t<<'\\n';
                if (!known_free_trace) throw std::runtime_error("Known-free trace failed");
              }
              if (finite_slave_assist) {
                const auto base=result.output;''')
    path.chmod(0o644); path.write_text(text)
