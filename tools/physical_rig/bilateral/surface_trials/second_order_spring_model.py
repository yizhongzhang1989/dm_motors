"""Private mode34: fixed two-pole slow memory with unchanged K, HF and first moment."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    shutil.copy2(Path(__file__).with_name('second_order_spring.hpp'),rig/'second_order_spring.hpp')
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp';s=p.read_text()
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30),"Unselected assistance mode");',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==34),"Unselected assistance mode");')
    s=replace_once(s,'  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if(c["progress_assist_mode"].as<int>()==34) {
    const double k=s.stiffness;
    require((k==20. || k==500.) && !c["nearest_feedforward"].as<bool>() &&
      c["spring_high_frequency_ratio"].as<double>()==(k==20. ? 35./20. : .1) &&
      c["spring_transition_time"].as<double>()==.5 &&
      c["local_damping"].as<double>()==.65 && c["coupling_damping"].as<double>()==.3 &&
      c["zero_start_spring"].as<bool>(),"Unselected two-pole spring settings");
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    p.chmod(0o644);p.write_text(s)
    p=rig/'fixture.cpp';s=p.read_text()
    s=replace_once(s,'#include "ordinary_k20_cp82d32_26_profile.hpp"',
        '#include "ordinary_k20_cp82d32_26_profile.hpp"\n#include "second_order_spring.hpp"')
    s=replace_once(s,'c["progress_assist_mode"].as<int>()==30;',
        'c["progress_assist_mode"].as<int>()==30 || c["progress_assist_mode"].as<int>()==34;')
    assert s.count('progress_assist_mode!=30)')==2
    s=s.replace('progress_assist_mode!=30)','progress_assist_mode!=30 && progress_assist_mode!=34)')
    s=replace_once(s,'    const bool zero_start_selected=c["zero_start_spring"].as<bool>();',
        '    const bool zero_start_selected=c["zero_start_spring"].as<bool>();\n'
        '    surface_research::SecondOrderSpring second_order_spring(progress_assist_mode==34 ? settings.stiffness : 500.);')
    s=replace_once(s,'    research_power_observer::open(argv[3], PHYSICS_HZ);', '''    std::ofstream second_order_trace;
    if(progress_assist_mode==34) {
      second_order_trace.open(std::string(argv[3])+".second-order.csv");
      if(!second_order_trace) {throw std::runtime_error("Cannot open two-pole spring observer");}
      second_order_trace << std::setprecision(17)
        << "tick,common_time,position_a,position_b,desired_a,desired_b,first,second,shaped\\n";
    }
    research_power_observer::open(argv[3], PHYSICS_HZ);''')
    s=replace_once(s,'      spring_response.reset();  // Production STOP retires internal spring state.',
        '      spring_response.reset();  // Production STOP retires internal spring state.\n      second_order_spring.reset();')
    s=replace_once(s,'''              desired = zero_start_selected ?
                surface_research::zero_start_reference(spring_response,desired,*synchronized,settings) :
                spring_response.reference(desired, *synchronized, settings);''', '''              if(progress_assist_mode==34) {
                const auto original=desired;
                desired=second_order_spring.reference(desired,*synchronized,settings);
                second_order_trace << k << ',' << synchronized->time << ',' << synchronized->position[0]
                  << ',' << synchronized->position[1] << ',' << original[0].p << ',' << original[1].p
                  << ',' << second_order_spring.first() << ',' << second_order_spring.second()
                  << ',' << second_order_spring.output() << '\\n';
              } else {
                desired = zero_start_selected ?
                  surface_research::zero_start_reference(spring_response,desired,*synchronized,settings) :
                  spring_response.reference(desired, *synchronized, settings);
              }''')
    s=replace_once(s,'          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"',
        '''          << (progress_assist_mode==34 ? ", \\"spring_second_order_memory\\": true, \\"spring_memory_pole_time\\": 0.25" : "")
          << ", \\"nearest_feedforward\\": false, \\"full_pair_prepublication_gate\\": 0.8"''')
    p.chmod(0o644);p.write_text(s)
