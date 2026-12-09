"""One fixed offline slow-input contrast; no production profile admission."""
from pathlib import Path
from inactive_spring_memory_model import replace_once


def install(source):
    source = Path(source)
    inc = source / 'include/dm_motor_bilateral_control'
    helper = inc / 'slow_spring_deadzone.hpp'
    assert not helper.exists()
    helper.write_bytes(Path(__file__).with_name(helper.name).read_bytes())
    p = inc / 'spring_response.hpp'
    s = replace_once(p.read_text(), '#include <cmath>',
                    '#include <cmath>\n#include "dm_motor_bilateral_control/slow_spring_deadzone.hpp"')
    s = replace_once(s, '  bool enabled() const', '''  void select_slow_spring_deadzone(bool selected) {
    if (time_ || parallel_enabled())
      throw std::logic_error("Slow-input selection requires unused nonparallel response");
    slow_spring_deadzone_ = selected;
  }
  bool slow_spring_deadzone_selected() const {return slow_spring_deadzone_;}

  bool enabled() const''')
    s = replace_once(s, '''      time_ = acquisition_time; previous_ = filtered_ = output_ = error;
      return output_;''', '''      time_ = acquisition_time; previous_ = filtered_ = output_ = error;
      if (slow_spring_deadzone_ && ratio_ != 1.) {
        filtered_ = surface_research::slow_spring_input(error);
        output_ = ratio_ * error + (1 - ratio_) * filtered_;
      }
      return output_;''')
    line = '    filtered_ = ((1 - a) * filtered_ + a * (error + previous_)) / (1 + a);'
    s = replace_once(s, line, '''    if (slow_spring_deadzone_ && ratio_ != 1.) {
      filtered_ = ((1 - a) * filtered_ + a *
        (surface_research::slow_spring_input(error) + surface_research::slow_spring_input(previous_))) / (1 + a);
    } else {
''' + line + '''
    }''')
    s = replace_once(s, '  double ratio_, tau_;',
                    '  double ratio_, tau_;\n  bool slow_spring_deadzone_{false};')
    p.chmod(0o644); p.write_text(s)

    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  if(c["inactive_spring_memory"]) {', '''  if(c["slow_spring_deadzone"]) {
    require(c["slow_spring_deadzone"].IsScalar() && c["slow_spring_deadzone"].as<bool>() &&
      transition.enabled && c["bounded_contact_release"].as<bool>() && c["inactive_spring_memory"].as<bool>(),
      "Slow-input contrast requires explicit inactive-memory bounded synthetic contact");
  }
  if(c["inactive_spring_memory"]) {''')
    s = replace_once(s, 'restored.remove("inactive_spring_memory");',
                    'restored.remove("slow_spring_deadzone"); restored.remove("inactive_spring_memory");')
    p.chmod(0o644); p.write_text(s)

    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    CommonVelocityResponse common_velocity_response(',
                    '    if(c["slow_spring_deadzone"])spring_response.select_slow_spring_deadzone(c["slow_spring_deadzone"].as<bool>());\n'
                    '    CommonVelocityResponse common_velocity_response(')
    p.chmod(0o644); p.write_text(s)
