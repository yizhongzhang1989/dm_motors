"""Install the default-off, resolution-margin hypothesis in a copied spring."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    root = Path(source)/'include/dm_motor_bilateral_control'
    root.chmod(root.stat().st_mode | 0o200)
    (root/'interval_spring_memory.hpp').write_bytes(
        Path(__file__).with_name('interval_spring_memory.hpp').read_bytes())
    p = root/'spring_response.hpp'
    s = replace_once(p.read_text(), '#include <cmath>',
        '#include <cmath>\n#include "dm_motor_bilateral_control/interval_spring_memory.hpp"')
    s = replace_once(s, '  bool enabled() const', '''  void select_interval_memory(double margin)
  {
    if (time_ || parallel_enabled() ||
      (margin!=0. && margin!=25./65535. && margin!=50./65535.)) {
      throw std::logic_error("Interval selection requires unused nonparallel response and 0/1/2 bins");
    }
    memory_margin_=margin;
  }
  double memory_margin() const {return memory_margin_;}

  bool enabled() const''')
    marker = '    output_ = ratio_ * error + (1 - ratio_) * filtered_;'
    s = replace_once(s, marker,
        '    if (memory_margin_>0.) {filtered_=surface_research::interval_spring_memory(filtered_,error,memory_margin_);}\n'
        + marker)
    s = replace_once(s, '  double ratio_, tau_;',
        '  double ratio_, tau_;\n  double memory_margin_{0.};')
    p.chmod(0o644); p.write_text(s)
