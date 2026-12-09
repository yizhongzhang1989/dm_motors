"""Install the explicit, default-off memory projection in a copied spring."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source) / 'include/dm_motor_bilateral_control'
    root.chmod(root.stat().st_mode | 0o200)
    (root/'bounded_spring_memory.hpp').write_bytes(
        Path(__file__).with_name('bounded_spring_memory.hpp').read_bytes())
    p = root/'spring_response.hpp'
    s = replace_once(p.read_text(), '#include <cmath>',
        '#include <cmath>\n#include "dm_motor_bilateral_control/bounded_spring_memory.hpp"')
    s = replace_once(s, '  bool enabled() const', '''  void select_bounded_memory(bool enabled)
  {
    if (time_ || parallel_enabled()) {
      throw std::logic_error("Memory selection requires an unused nonparallel response");
    }
    bounded_memory_=enabled;
  }
  bool bounded_memory() const {return bounded_memory_;}

  bool enabled() const''')
    marker = '    output_ = ratio_ * error + (1 - ratio_) * filtered_;'
    s = replace_once(s, marker,
        '    if (bounded_memory_) {filtered_=surface_research::bounded_spring_memory(filtered_,error);}\n'
        + marker)
    s = replace_once(s, '  double ratio_, tau_;',
        '  double ratio_, tau_;\n  bool bounded_memory_{false};')
    p.chmod(0o644); p.write_text(s)
