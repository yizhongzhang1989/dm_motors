"""Offline received-signal B friction observer, fixed NOPI+A residual baseline."""
from pathlib import Path
from source_priority import replace_once

def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'free_friction_observer.hpp').write_bytes(Path(__file__).with_name('free_friction_observer.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    text=replace_once(p.read_text(),
        'inline void validate_model(const YAML::Node & models,const Selection & s)\n{',
        '''inline void validate_model(const YAML::Node & input_models,const Selection & s)
{
  auto models=YAML::Clone(input_models);
  if(models["session255_zero_B"]) {
    require(models["session255_zero_B"].as<bool>() && s.zero_friction && s.stiffness==20.,
      "Zero-B corner requires explicitly selected zero-AC K20 test");
    const auto bp=models["motors"]["motor_2"]["parameters"];
    for(const char * key:{"static_friction","coulomb_friction","viscous_friction"})
      require(bp[key].as<double>()==0.,"Zero-B corner requires all three friction terms zero");
    const auto original=YAML::LoadFile(t7_cp82d32_26::parent_model);
    models["motors"]["motor_2"]["parameters"]["static_friction"]=.24;
    models["motors"]["motor_2"]["parameters"]["coulomb_friction"]=.128;
    models["motors"]["motor_2"]["parameters"]["viscous_friction"]=original["motors"]["motor_2"]["parameters"]["viscous_friction"];
    models.remove("session255_zero_B");
  }''')
    old='  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode"); restored.remove("tx_residual_mode");'
    text=replace_once(text,old,'''  if(c["free_friction_observer"] && c["free_friction_observer"].as<bool>()) {
    require(c["known_free_follower_mode"].as<int>()==1 && c["tx_residual_mode"].as<int>()==1 &&
      range && s.stiffness==20. && s.contact_input,
      "Free friction observer requires bound NOPI/A-only residual K20 plan");
  }
  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode"); restored.remove("tx_residual_mode"); restored.remove("free_friction_observer");''')
    p.chmod(0o644);p.write_text(text)
    p=rig/'fixture.cpp';text='#include "free_friction_observer.hpp"\n'+p.read_text()
    text=replace_once(text,'    std::ofstream known_free_trace;','''    const bool free_friction_enabled=c["free_friction_observer"] && c["free_friction_observer"].as<bool>();
    surface_research::FreeFrictionObserver free_friction;
    std::ofstream free_friction_trace;
    if(free_friction_enabled) {
      free_friction_trace.open(std::string(argv[3])+".free-friction.csv");
      if(!free_friction_trace) throw std::runtime_error("Cannot write free-friction trace");
      free_friction_trace<<std::setprecision(17)<<"tick,time,raw_v,raw_t,permission,delayed_v,delayed_t,matched_v,matched_t,qv,qt,raw_estimate,bounded_estimate,filtered_estimate,contact_weight,extra_b,base_ff_b,full_ff_b\\n";
    }
    std::ofstream known_free_trace;''')
    text=replace_once(text,'      slave_progress_hold.reset(); known_free_follower.reset();',
        '      slave_progress_hold.reset(); known_free_follower.reset(); free_friction.reset();')
    anchor="                known_free_trace<<k<<','<<synchronized->time<<','"
    text=replace_once(text,anchor,"""                if(free_friction_enabled) {
                  const double raw_v=control_samples[1].velocity,raw_t=control_samples[1].torque;
                  const bool permission=known_free_follower.contact_weight(control_samples[1].position)==0.;
                  const auto observed=free_friction.update(control_samples[1].time,
                    std::clamp(raw_v+limits[1].mapping.v/4095.,-limits[1].mapping.v,limits[1].mapping.v),
                    std::clamp(raw_t+limits[1].mapping.t/4095.,-limits[1].mapping.t,limits[1].mapping.t),permission);
                  const double extra=(1.-step.contact_weight)*observed.filtered_estimate;
                  const double before=result.output.targets[1].t;
                  desired[1].t+=extra;
                  result.output=symmetric_targets(desired,control_samples,limits,settings,1,
                    ab_ff_probe ? probe_requested : std::array<double,2>{},synchronized);
                  free_friction_trace<<k<<','<<control_samples[1].time<<','<<raw_v<<','<<raw_t<<','
                    <<permission<<','<<observed.delayed_velocity<<','<<observed.delayed_torque<<','
                    <<observed.matched_velocity<<','<<observed.matched_torque<<','<<observed.q_velocity<<','
                    <<observed.q_torque<<','<<observed.raw_estimate<<','<<observed.bounded_estimate<<','
                    <<observed.filtered_estimate<<','<<step.contact_weight<<','<<extra<<','<<before<<','
                    <<result.output.targets[1].t<<'\\n';
                  if(!free_friction_trace) throw std::runtime_error("Free-friction trace failed");
                }
                known_free_trace<<k<<','<<synchronized->time<<','""")
    p.chmod(0o644);p.write_text(text)
