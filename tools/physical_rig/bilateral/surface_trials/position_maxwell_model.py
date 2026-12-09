"""Private mode36:30Nm/rad/.04s position-Maxwell branch; DC K unchanged, HF +30."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    shutil.copy2(Path(__file__).with_name('position_maxwell_spring.hpp'),rig/'position_maxwell_spring.hpp')
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30),"Unselected assistance mode");',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==36),"Unselected assistance mode");')
    s=replace_once(s,'  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if(c["progress_assist_mode"].as<int>()==36) {
    const double k=s.stiffness;
    require((k==20. || k==500.) && !c["nearest_feedforward"].as<bool>() &&
      c["spring_high_frequency_ratio"].as<double>()==(k==20. ? 35./20. : .1) &&
      c["spring_transition_time"].as<double>()==.5 &&
      c["local_damping"].as<double>()==.65 && c["coupling_damping"].as<double>()==.3 &&
      c["zero_start_spring"].as<bool>(),"Unselected position-maxwell spring settings");
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'#include "ordinary_k20_cp82d32_26_profile.hpp"',
        '#include "ordinary_k20_cp82d32_26_profile.hpp"\n#include "position_maxwell_spring.hpp"')
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30;',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==36;')
    assert s.count('progress_assist_mode!=30)')==2
    s=s.replace('progress_assist_mode!=30)','progress_assist_mode!=30 && progress_assist_mode!=36)')
    s=replace_once(s,'    const bool zero_start_selected=c["zero_start_spring"].as<bool>();',
        '    const bool zero_start_selected=c["zero_start_spring"].as<bool>();\n'
        '    surface_research::PositionMaxwellSpring position_maxwell_spring(progress_assist_mode==36 ? settings.stiffness : 500.);')
    s=replace_once(s,'    research_power_observer::open(argv[3], PHYSICS_HZ);', '''    std::ofstream position_maxwell_trace;
    if(progress_assist_mode==36) {
      position_maxwell_trace.open(std::string(argv[3])+".position-maxwell.csv");
      if(!position_maxwell_trace) {throw std::runtime_error("Cannot open position-maxwell spring observer");}
      position_maxwell_trace << std::setprecision(17)
        << "tick,common_time,position_a,position_b,desired_a,desired_b,first,second,shaped\\n";
    }
    research_power_observer::open(argv[3], PHYSICS_HZ);''')
    s=replace_once(s,'      spring_response.reset();  // Production STOP retires internal spring state.',
        '      spring_response.reset();  // Production STOP retires internal spring state.\n      position_maxwell_spring.reset();')
    s=replace_once(s,'''              desired = zero_start_selected ?
                surface_research::zero_start_reference(spring_response,desired,*synchronized,settings) :
                spring_response.reference(desired, *synchronized, settings);''', '''              if(progress_assist_mode==36) {
                const auto original=desired;
                desired=position_maxwell_spring.reference(desired,*synchronized,settings);
                position_maxwell_trace << k << ',' << synchronized->time << ',' << synchronized->position[0]
                  << ',' << synchronized->position[1] << ',' << original[0].p << ',' << original[1].p
                  << ',' << position_maxwell_spring.first() << ',' << position_maxwell_spring.second()
                  << ',' << position_maxwell_spring.output() << '\\n';
              } else {
                desired = zero_start_selected ?
                  surface_research::zero_start_reference(spring_response,desired,*synchronized,settings) :
                  spring_response.reference(desired, *synchronized, settings);
              }''')
    s=replace_once(s,'          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"',
        '''          << (progress_assist_mode==36 ? ", \\"spring_position_maxwell\\": true, \\"spring_base_memory_time\\": 0.5, \\"spring_position_maxwell_time\\": 0.04, \\"spring_position_maxwell_stiffness\\": 30.0" : "")
          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"''')
    p.chmod(0o644);p.write_text(s)
