"""Finite model-only load bound, original hardguards and controlled STOP retained."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'bounded_contact_release.hpp').write_bytes(Path(__file__).with_name('bounded_contact_release.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'  if(transition.enabled) {', '''  if(c["bounded_contact_release"]) {
    require(c["bounded_contact_release"].IsScalar() && c["bounded_contact_release"].as<bool>() &&
      transition.enabled,"Bounded release requires explicit synthetic-contact model");
  }
  if(transition.enabled) {''')
    s=replace_once(s,'  auto restored=YAML::Clone(c); restored.remove("known_surface_transition_model");',
      '  auto restored=YAML::Clone(c); restored.remove("bounded_contact_release"); restored.remove("known_surface_transition_model");')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s='#include "bounded_contact_release.hpp"\n'+p.read_text()
    s=replace_once(s,'    const auto transition_model=surface_research::KnownSurfaceModel::read(c);',
      '''    const bool bounded_contact_release=c["bounded_contact_release"] && c["bounded_contact_release"].as<bool>();
    surface_research::BoundedContactRelease bounded_release;
    std::ofstream bounded_trace;
    if(bounded_contact_release) {
      bounded_trace.open(std::string(argv[3])+".bounded-release.csv");
      if(!bounded_trace)throw std::runtime_error("Cannot write bounded-load evidence");
      bounded_trace<<std::setprecision(17)<<"tick,receive_tick,source,estimate,trigger,raw_p,raw_v,command_hex,sample_sequence,b_receive_tick,b_position\\n";
    }
    const auto transition_model=surface_research::KnownSurfaceModel::read(c);''')
    # Defined after c_withdraw, so both feedback and dispatch can retire C's
    # source immediately without recursing through command construction.
    s=replace_once(s,'    auto c_stop = [&](Tick k) {',
      '''    auto bounded_observe = [&](Tick k, Tick received, double estimate,
      surface_research::BoundedContactRelease::Source source,const dm_motor::Frame& frame,std::uint64_t sequence=0) {
      const bool trigger=bounded_release.observe(k,received,estimate,source);
      bounded_trace<<k<<','<<received<<','<<static_cast<int>(source)<<','<<estimate<<','<<trigger<<','
        <<native_position[2]<<','<<latest[2].velocity<<','
        <<(source==surface_research::BoundedContactRelease::Source::Preview?bytes(frame):"-")<<','
        <<sequence<<','<<delivered_at[1]<<','<<latest[1].position<<'\\n';
      if(!bounded_trace)throw std::runtime_error("Bounded-load evidence failed");
      if(trigger) {
        fixed_release_tick=k;c_withdraw(k);
        probe_events<<k*dt<<",bounded_contact_release,3,"<<estimate<<",0.5\\n";
      }
      return trigger;
    };
    auto c_stop = [&](Tick k) {''')
    s=replace_once(s,'          if (f.axis < 2 && probe_stop_at >= 0 && probe_disable_confirmed[f.axis] < 0 &&',
      '''          if(bounded_contact_release && f.axis==2 && probe_stop_at<0 &&
            c_stage_requested[2]>=0 && c_stage_requested[3]<0 && decoded->status==1) {
            bounded_observe(k,f.received,native,surface_research::BoundedContactRelease::Source::Received,
              f.frame,f.sequence);
          }
          if (f.axis < 2 && probe_stop_at >= 0 && probe_disable_confirmed[f.axis] < 0 &&''')
    s=replace_once(s,'''                  c_mit(k, dm_motor::mit_frame(3,
                    {target.position, target.velocity, target.kp, target.kd, target.torque}, pars[2].motor.mapping), stage);''',
      '''                  const auto proposed=dm_motor::mit_frame(3,
                    {target.position,target.velocity,target.kp,target.kd,target.torque},pars[2].motor.mapping);
                  if(bounded_contact_release && stage==PendingCommand::CStage::Plan) {
                    const auto decoded=dm_motor::decode_mit(proposed,pars[2].motor.mapping);
                    const double estimate=decoded.kp*(decoded.p-native_position[2])+
                      decoded.kd*(decoded.v-latest[2].velocity)+decoded.t;
                    if(bounded_observe(k,delivered_at[2],estimate,
                      surface_research::BoundedContactRelease::Source::Preview,proposed))continue;
                  }
                  c_mit(k,proposed,stage);''')
    s=replace_once(s,'          fixed_release_tick == c_stage_requested[2] + PHYSICS_HZ * 26 &&',
      '''          (bounded_contact_release ? bounded_release.event().tick==fixed_release_tick &&
            fixed_release_tick>=c_stage_requested[2] && fixed_release_tick<c_stage_requested[2]+PHYSICS_HZ*26 :
            fixed_release_tick==c_stage_requested[2]+PHYSICS_HZ*26) &&''')
    s=replace_once(s,'          c_stage_mit_counts[2] == 13000u &&',
      '''          c_stage_mit_counts[2] == (bounded_contact_release ?
            unsigned((fixed_release_tick-c_stage_requested[2]+period-1)/period) : 13000u) &&''')
    s=replace_once(s,'      if(transition_model.enabled) {\n        summary <<',
      '''      if(bounded_contact_release) {
        const auto& event=bounded_release.event();
        summary<<",\\n  \\"bounded_contact_release\\": {\\"threshold\\":0.5,\\"event_tick\\":"<<event.tick
          <<",\\"receive_tick\\":"<<event.receive_tick<<",\\"source\\":"<<static_cast<int>(event.source)
          <<",\\"estimate\\":"<<event.estimate<<",\\"hard_limits_unchanged\\":true}";
      }
      if(transition_model.enabled) {
        summary <<''')
    p.chmod(0o644);p.write_text(s)
