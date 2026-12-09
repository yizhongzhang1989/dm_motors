"""Install the causal native80 slow branch in a COPY of the session258 fixture."""
from pathlib import Path
from inactive_spring_memory_model import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    for name in ('native80_pair.hpp','native80_feed.hpp','dual_rate_spring.hpp'):
        (rig/name).write_bytes(Path(__file__).with_name(name).read_bytes())
    path=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    text=path.read_text()
    text=replace_once(text,'  if(c["inactive_spring_memory"]) {','''  if(c["dual_rate_native80"]) {
    require(c["dual_rate_native80"].as<bool>() && transition.enabled &&
      c["inactive_spring_memory"].as<bool>() && c["bounded_contact_release"].as<bool>() &&
      c["native80_sensor_stress"].IsScalar(),
      "Native80 dual-rate is restricted to explicit offline bounded contact");
  } else { require(!c["native80_sensor_stress"], "Unselected native80 stress"); }
  if(c["inactive_spring_memory"]) {''')
    text=replace_once(text,'auto restored=YAML::Clone(c); restored.remove("inactive_spring_memory");',
        'auto restored=YAML::Clone(c); restored.remove("dual_rate_native80"); restored.remove("native80_sensor_stress"); restored.remove("inactive_spring_memory");')
    path.chmod(0o644);path.write_text(text)
    path=rig/'fixture.cpp';text='#include "native80_feed.hpp"\n#include "dual_rate_spring.hpp"\n'+path.read_text()
    text=replace_once(text,'    CommonVelocityResponse common_velocity_response(','''    const bool dual_native_selected=c["dual_rate_native80"] && c["dual_rate_native80"].as<bool>() && spring_response.enabled();
    std::optional<surface_research::Native80Feed> native80_feed;
    surface_research::DualRateSpring dual_spring(spring_response.ratio(),spring_response.transition_time());
    std::ofstream dual_trace;
    if(dual_native_selected) {
      if(PHYSICS_HZ!=32000 || command_delay!=32 || feedback_delay!=32)
        throw std::invalid_argument("Native80 model requires fixed32kHz and1ms base transport");
      native80_feed.emplace(std::string(argv[3])+".native80.csv",c["native80_sensor_stress"].as<bool>());
      dual_trace.open(std::string(argv[3])+".dual-rate.csv");
      if(!dual_trace)throw std::runtime_error("Cannot write dual-rate state trace");
      dual_trace<<std::setprecision(17)<<"tick,compact_ns,native_ns,qa,qb,oa,ob,lo_a,hi_a,lo_b,hi_b,compact_error,native_error,weight,slow,output,advanced,reset,first\\n";
    }
    CommonVelocityResponse common_velocity_response(''')
    text=replace_once(text,'      spring_response.reset();  // Production STOP retires internal spring state.', '''      spring_response.reset();  // Production STOP retires internal spring state.
      dual_spring.reset();if(native80_feed)native80_feed->retire();''')
    text=replace_once(text,'      const double now = k * dt;','''      const double now = k * dt;
      if(native80_feed) {
        try {native80_feed->poll(k,motors);}
        catch(const std::exception&) {probe_fail(k,"native80_input",0,1.,0.);}
      }''')
    text=replace_once(text,'        const bool synchronization_ready = position_mode != "synchronized" ||\n          (seen[0] && seen[1] && pairs.common_time_positions(now,\n          number("synchronization_max_age", .02), number("synchronization_max_bracket_gap", .008)));', '''        const bool native_ready=!native80_feed || bool(native80_feed->pairs.pair(k*31250));
        const bool synchronization_ready = native_ready && (position_mode != "synchronized" ||
          (seen[0] && seen[1] && pairs.common_time_positions(now,
          number("synchronization_max_age", .02), number("synchronization_max_bracket_gap", .008))));''')
    text=replace_once(text,'              if(inactive_spring_memory) {','''              if(native80_feed) {
                const auto pair=native80_feed->pairs.pair(k*31250);
                if(!pair)throw std::runtime_error("Missing native80 causal pair");
                if(!native80_feed->pairs.origin())native80_feed->pairs.bind_origin(k*31250);
                const auto& origin=*native80_feed->pairs.origin();
                const double native_error=(pair->position[0]-origin.position[0])-
                  settings.direction*(pair->position[1]-origin.position[1]);
                const double weight=known_free_follower.contact_weight(synchronized->position[1]);
                const auto step=dual_spring.update({k*31250,
                  static_cast<std::int64_t>(std::llround(synchronized->time*1e9)),pair->common_ns,
                  spring_raw,native_error,weight});
                const double change=step.shaped_error-spring_raw;
                desired[0].p-=.5*change;desired[1].p+=.5*settings.direction*change;
                dual_trace<<k<<','<<std::llround(synchronized->time*1e9)<<','<<pair->common_ns<<','
                  <<pair->position[0]<<','<<pair->position[1]<<','<<origin.position[0]<<','<<origin.position[1]<<','
                  <<pair->lower_ns[0]<<','<<pair->upper_ns[0]<<','<<pair->lower_ns[1]<<','<<pair->upper_ns[1]<<','
                  <<spring_raw<<','<<native_error<<','<<weight<<','<<step.slow_state<<','<<step.shaped_error<<','
                  <<step.slow_advanced<<','<<step.inactive_reset<<','<<step.first_zero<<'\\n';
                if(!dual_trace)throw std::runtime_error("Dual-rate trace failed");
              } else if(inactive_spring_memory) {''')
    path.chmod(0o644);path.write_text(text)
