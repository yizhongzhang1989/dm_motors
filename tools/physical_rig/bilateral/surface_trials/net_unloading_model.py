"""One fixed, default-off net-unloading memory overlay on the frozen HF50 model."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source = Path(source)
    inc = source / 'include/dm_motor_bilateral_control'
    inc.chmod(0o755)
    helper = inc / 'net_unloading_memory.hpp'
    assert not helper.exists()
    shutil.copy2(Path(__file__).with_name(helper.name), helper)

    def save(p, s):
        p.chmod(0o644)
        p.write_text(s)

    p = inc / 'spring_response.hpp'
    s = replace_once(p.read_text(), '#include <cmath>',
                    '#include <cmath>\n#include "dm_motor_bilateral_control/net_unloading_memory.hpp"')
    s = replace_once(s, '  bool enabled() const', '''  void select_net_unloading_memory(bool enabled)
  {
    if (time_ || parallel_enabled()) {
      throw std::logic_error("Net-unloading selection requires unused nonparallel response");
    }
    net_unloading_memory_ = enabled;
  }
  bool net_unloading_memory_selected() const {return net_unloading_memory_;}
  double net_unloading_play() const {return net_unloading_play_;}

  bool enabled() const''')
    s = replace_once(s, '    time_.reset(); previous_ = filtered_ = output_ = 0;',
                    '    time_.reset(); previous_ = filtered_ = output_ = 0; net_unloading_play_ = 0.;')
    s = replace_once(s, '      time_ = acquisition_time; previous_ = filtered_ = output_ = error;',
                    '      time_ = acquisition_time; previous_ = filtered_ = output_ = error;\n'
                    '      if (net_unloading_memory_) {net_unloading_play_ = error;}')
    marker = '    filtered_ = ((1 - a) * filtered_ + a * (error + previous_)) / (1 + a);'
    s = replace_once(s, marker, '''    if (net_unloading_memory_) {
      const double free_state = ((1 - a) * filtered_ + a * (error + previous_)) / (1 + a);
      const auto step = surface_research::net_unloading_memory(free_state, error, net_unloading_play_);
      const double output = ratio_ * error + (1 - ratio_) * step.memory;
      if (!std::isfinite(output)) {throw std::runtime_error("Nonfinite net-unloading response state");}
      filtered_ = step.memory; net_unloading_play_ = step.play; output_ = output;
      previous_ = error; time_ = acquisition_time;
      return output_;
    }
''' + marker)
    s = replace_once(s, '  double ratio_, tau_;',
                    '  double ratio_, tau_;\n  bool net_unloading_memory_{false};\n  double net_unloading_play_{0.};')
    save(p, s)

    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  if (c["slave_overrun_brake"] && !range) {', '''  if (c["net_unloading_memory"]) {
    require(range && c["net_unloading_memory"].IsScalar() &&
      c["net_unloading_memory"].as<bool>(), "Net-unloading memory requires explicit true on HF50 range");
  }
  if (c["slave_overrun_brake"] && !range) {''')
    s = replace_once(s, 'restored.remove("slave_overrun_brake");',
                    'restored.remove("slave_overrun_brake"); restored.remove("net_unloading_memory");')
    save(p, s)

    p = source / 'probe/three_motor_rig/fixture.cpp'
    s = replace_once(p.read_text(), '    CommonVelocityResponse common_velocity_response(',
                    '    if (c["net_unloading_memory"]) {spring_response.select_net_unloading_memory(c["net_unloading_memory"].as<bool>());}\n'
                    '    CommonVelocityResponse common_velocity_response(')
    token = '          << ", \\\"native_P_request\\\": 0, \\\"native_D_request\\\": " << native_gains(settings).kd'
    s = replace_once(s, token,
                    '          << (spring_response.net_unloading_memory_selected() ? ", \\\"net_unloading_memory\\\": true, \\\"play_halfwidth_position_bins\\\": 1, \\\"unloading_distance_position_bins\\\": 2" : "")\n' + token)
    save(p, s)
