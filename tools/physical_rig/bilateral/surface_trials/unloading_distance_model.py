"""Install one default-off, model-only unloading-memory hypothesis on HF50."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source = Path(source)
    inc = source / 'include/dm_motor_bilateral_control'
    inc.chmod(0o755)
    helper = inc / 'unloading_distance_memory.hpp'
    assert not helper.exists()
    shutil.copy2(Path(__file__).with_name(helper.name), helper)

    def save(p, s):
        p.chmod(0o644)
        p.write_text(s)

    p = inc / 'spring_response.hpp'
    s = replace_once(p.read_text(), '#include <cmath>',
                    '#include <cmath>\n#include "dm_motor_bilateral_control/unloading_distance_memory.hpp"')
    s = replace_once(s, '  bool enabled() const', '''  void select_unloading_distance_memory(bool enabled)
  {
    if (time_ || parallel_enabled()) {
      throw std::logic_error("Unloading selection requires unused nonparallel response");
    }
    unloading_distance_memory_ = enabled;
  }
  bool unloading_distance_memory_selected() const {return unloading_distance_memory_;}

  bool enabled() const''')
    marker = '    filtered_ = ((1 - a) * filtered_ + a * (error + previous_)) / (1 + a);'
    s = replace_once(s, marker, '''    if (unloading_distance_memory_) {
      const double free_state = ((1 - a) * filtered_ + a * (error + previous_)) / (1 + a);
      const double state = surface_research::unloading_distance_memory(free_state, error, previous_);
      const double output = ratio_ * error + (1 - ratio_) * state;
      if (!std::isfinite(output)) {throw std::runtime_error("Nonfinite unloading response state");}
      filtered_ = state; output_ = output; previous_ = error; time_ = acquisition_time;
      return output_;
    }
''' + marker)
    s = replace_once(s, '  double ratio_, tau_;',
                    '  double ratio_, tau_;\n  bool unloading_distance_memory_{false};')
    save(p, s)

    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  if (c["slave_overrun_brake"] && !range) {', '''  if (c["unloading_distance_memory"]) {
    require(range && c["unloading_distance_memory"].IsScalar() &&
      c["unloading_distance_memory"].as<bool>(), "Unloading memory requires explicit true on HF50 range");
  }
  if (c["slave_overrun_brake"] && !range) {''')
    s = replace_once(s, 'restored.remove("slave_overrun_brake");',
                    'restored.remove("slave_overrun_brake"); restored.remove("unloading_distance_memory");')
    save(p, s)

    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    CommonVelocityResponse common_velocity_response(',
                    '    if (c["unloading_distance_memory"]) {spring_response.select_unloading_distance_memory(c["unloading_distance_memory"].as<bool>());}\n'
                    '    CommonVelocityResponse common_velocity_response(')
    token = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    s = replace_once(s, token,
                    '          << (spring_response.unloading_distance_memory_selected() ? ", \\\"unloading_distance_memory\\\": true, \\\"unloading_distance_position_bins\\\": 2" : "")\n' + token)
    save(p, s)
