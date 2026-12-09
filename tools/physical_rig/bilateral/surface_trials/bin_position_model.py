"""Private mode32: causal bin-consistent positions for the host spring only."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source=Path(source);rig=source/'probe/three_motor_rig'
    shutil.copy2(Path(__file__).with_name('bin_consistent_position.hpp'),rig/'bin_consistent_position.hpp')
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30),"Unselected assistance mode");',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==32),"Unselected assistance mode");')
    s=replace_once(s,'  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if(c["progress_assist_mode"].as<int>()==32) {
    const double k=s.stiffness;
    require((k==20. || k==500.) && !c["nearest_feedforward"].as<bool>() &&
      c["spring_high_frequency_ratio"].as<double>()==(k==20. ? 35./20. : .1) &&
      c["spring_transition_time"].as<double>()==.5 &&
      c["local_damping"].as<double>()==.65 && c["coupling_damping"].as<double>()==.3 &&
      c["zero_start_spring"].as<bool>(),"Unselected bin-position settings");
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'#include "ordinary_k20_cp82d32_26_profile.hpp"','#include "ordinary_k20_cp82d32_26_profile.hpp"\n#include "bin_consistent_position.hpp"')
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30;',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==32;')
    assert s.count('progress_assist_mode!=30)')==2
    s=s.replace('progress_assist_mode!=30)','progress_assist_mode!=30 && progress_assist_mode!=32)')
    s=replace_once(s,'    FeedbackPairs pairs;','''    FeedbackPairs pairs,bin_pairs;
    std::array<surface_research::BinConsistentPosition,2> bin_positions;''')
    s=replace_once(s,'    research_power_observer::open(argv[3], PHYSICS_HZ);', '''    std::ofstream bin_samples,bin_spring;
    if(progress_assist_mode==32) {
      bin_samples.open(std::string(argv[3])+".bin-position.csv");
      bin_spring.open(std::string(argv[3])+".bin-spring.csv");
      if(!bin_samples || !bin_spring) {throw std::runtime_error("Cannot write bin position evidence");}
      bin_samples << std::setprecision(17)
        << "axis,sequence,receive_time,delivery_tick,raw_position,midpoint_velocity,estimated_position\\n";
      bin_spring << std::setprecision(17)
        << "tick,common_time,raw_a,raw_b,estimated_a,estimated_b\\n";
    }
    research_power_observer::open(argv[3], PHYSICS_HZ);''')
    s=replace_once(s,'          pairs.push(f.axis, latest[f.axis]);','''          pairs.push(f.axis, latest[f.axis]);
          if(progress_assist_mode==32) {
            auto selected=latest[f.axis];
            const double midpoint=std::clamp(selected.velocity+limits[f.axis].mapping.v/4095.,
              -limits[f.axis].mapping.v,limits[f.axis].mapping.v);
            selected.position=bin_positions[f.axis].update(selected.time,selected.position,midpoint);
            bin_pairs.push(f.axis,selected);
            bin_samples << f.axis+1 << ',' << f.sequence << ',' << selected.time << ',' << k
              << ',' << latest[f.axis].position << ',' << midpoint << ',' << selected.position << '\\n';
          }''')
    s=replace_once(s,"            controls << ',' << rejection_reason << '\\n';",'''            controls << ',' << rejection_reason << '\\n';
            if(synchronized && progress_assist_mode==32) {
              const auto selected=bin_pairs.common_time_positions(now,
                number("synchronization_max_age",.02),number("synchronization_max_bracket_gap",.008));
              if(!selected || selected->time!=synchronized->time || selected->bracket_gap!=synchronized->bracket_gap ||
                selected->latest_age!=synchronized->latest_age) {
                throw std::runtime_error("Bin spring requires the unchanged accepted feedback timing");
              }
              bin_spring << k << ',' << synchronized->time << ',' << synchronized->position[0]
                << ',' << synchronized->position[1] << ',' << selected->position[0] << ',' << selected->position[1] << '\\n';
              synchronized->position=selected->position;
            }''')
    s=replace_once(s,'          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"',
        '''          << (progress_assist_mode==32 ? ", \\"spring_bin_consistent_position\\": true" : "")
          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"''')
    p.chmod(0o644);p.write_text(s)
