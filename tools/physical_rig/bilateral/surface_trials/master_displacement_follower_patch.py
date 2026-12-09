"""Explicit opt-in integration into the frozen 448 helper; no hardware action."""
def stage(original):
    edits=[
        ('#include <stdexcept>', '#include <stdexcept>\n#include "master_displacement_feedforward.hpp"'),
        ('bool integral_enabled)\n  : lower_', 'bool integral_enabled, bool displacement_enabled=false)\n  : lower_'),
        ('integral_enabled_(integral_enabled) {', 'integral_enabled_(integral_enabled), displacement_enabled_(displacement_enabled) {\n    if(integral_enabled && displacement_enabled)\n      throw std::invalid_argument("Displacement assistance cannot combine with PI");'),
        ('    KnownFreeStep result;', '    auto proposed_displacement=displacement_;\n    const double added=displacement_enabled_ ? proposed_displacement.update(time,position[0],weight,direction).output : 0.;\n    KnownFreeStep result;'),
        ('    if (!std::isfinite(next)', '    result.extra_ff[1]+=added;\n    if (!std::isfinite(next)'),
        ('    integral_=next; error_', '    displacement_=proposed_displacement;\n    integral_=next; error_'),
        ('seen_=false;}\n  double integral()', 'seen_=false;displacement_.reset();}\n  double integral()'),
        ('  bool integral_enabled_;', '  bool integral_enabled_;\n  bool displacement_enabled_;\n  MasterDisplacementFeedforward displacement_;'),
    ]
    value=original
    for before,after in edits:
        assert value.count(before)==1,before
        value=value.replace(before,after)
    restored=value
    for before,after in reversed(edits):
        assert restored.count(after)==1
        restored=restored.replace(after,before)
    assert restored==original
    return value,edits
