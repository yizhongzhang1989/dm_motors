"""Private mode27: replace only peer-reference velocity, assistance off.

An 80ms position secant reduces one compact-position bin to .00477rad/s,
below the .02442rad/s velocity bin. Native damping and safety feedback remain
unchanged. This is a delayed mean velocity, not instantaneous velocity truth.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    helper=rig/'position_window_velocity.hpp'
    assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    token='c["progress_assist_mode"].as<int>()==25)'
    assert s.count(token)==4
    s=s.replace(token,'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==27)')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s='#include "position_window_velocity.hpp"\n'+p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==25;',
        'c["progress_assist_mode"].as<int>()==25 || c["progress_assist_mode"].as<int>()==27;')
    assert s.count('progress_assist_mode!=25)')==2
    s=s.replace('progress_assist_mode!=25)','progress_assist_mode!=25 && progress_assist_mode!=27)')
    s=replace_once(s,'    std::array<PeerVelocityFilter, 2> filters;',
        '    std::array<PeerVelocityFilter, 2> filters;\n    std::array<surface_research::PositionWindowVelocity, 2> position_velocity;')
    s=replace_once(s,'      spring_response.reset();  // Production STOP retires internal spring state.',
        '      for (auto & filter : position_velocity) {filter.reset();}\n      spring_response.reset();  // Production STOP retires internal spring state.')
    s=replace_once(s,'    research_power_observer::open(argv[3], PHYSICS_HZ);',
        '''    research_power_observer::open(argv[3], PHYSICS_HZ);
    std::ofstream position_velocity_trace;
    if (progress_assist_mode==27) {
      position_velocity_trace.open(std::string(argv[3])+".position-velocity.csv");
      if (!position_velocity_trace) {throw std::runtime_error("Cannot open position velocity observer");}
      position_velocity_trace<<std::setprecision(17)<<"tick,axis,sample_time,position,reference_velocity,midpoint_velocity\\n";
    }''')
    s=replace_once(s,'              filtered[i] = filters[i].update(midpoint, latest[i].time);',
        '''              filtered[i] = progress_assist_mode==27 ?
                position_velocity[i].update(latest[i].position,latest[i].time) :
                filters[i].update(midpoint, latest[i].time);
              if (progress_assist_mode==27) {
                position_velocity_trace<<k<<','<<i+1<<','<<latest[i].time<<','<<latest[i].position<<','
                  <<filtered[i]<<','<<midpoint<<'\\n';
                if (!position_velocity_trace) {throw std::runtime_error("Position velocity observer write failure");}
              }''')
    token='          << ((progress_assist_mode==23 || progress_assist_mode==25) ?'
    s=replace_once(s,token,
        '          << (progress_assist_mode==27 ? ", \\\"peer_position_velocity_window\\\": 0.080" : "")\n'+token)
    p.chmod(0o644);p.write_text(s)
