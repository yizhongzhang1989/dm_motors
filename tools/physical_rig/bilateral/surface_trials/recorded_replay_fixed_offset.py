"""Offline replay adapter: optional common absolute shaft offset across recordings.

The original phase-based default and all device/coupling dynamics are retained.
This adds no hardware transport, controller behavior, fitting or admission.
"""


def transform(source):
    old = 'link.offset=initial[0]+initial[2]-phase*link.half_gap;link.validate();'
    new = '''link.offset=initial[0]+initial[2]-phase*link.half_gap;
 if(c["fixed_coupling_offset"]){
  const double offset=c["fixed_coupling_offset"].as<double>();
  require(std::isfinite(offset) && std::abs(offset)<50.,"Invalid fixed shaft offset");
  link.offset=offset;
 }
 link.validate();'''
    if source.count(old) != 1 or source.count('#include <array>') != 1:
        raise ValueError('Unexpected recorded replay source')
    return source.replace('#include <array>', '#include <array>\n#include <cmath>').replace(old, new)
