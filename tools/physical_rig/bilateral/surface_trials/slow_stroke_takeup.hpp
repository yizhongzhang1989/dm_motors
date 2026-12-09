#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace surface_research {
// Position input only. Stop timing, gains and physical guards are elsewhere.
inline int slow_stroke_takeup_code(std::size_t index) {
  if (index > 13000) throw std::invalid_argument("Fixed 26 s takeup index required");
  constexpr std::array<int64_t,8> ticks{{0,500,625,2500,2625,6500,6625,13000}};
  constexpr std::array<int64_t,8> codes{{0,0,56,56,0,0,56,56}};
  const auto i=static_cast<int64_t>(index);
  for (std::size_t j=1;j<ticks.size();++j) {
    if (i<=ticks[j]) {
      const auto d=ticks[j]-ticks[j-1];
      const auto n=codes[j-1]*d+(codes[j]-codes[j-1])*(i-ticks[j-1]);
      return static_cast<int>((n+d/2)/d);
    }
  }
  throw std::logic_error("Missing takeup interval");
}
} // namespace surface_research
