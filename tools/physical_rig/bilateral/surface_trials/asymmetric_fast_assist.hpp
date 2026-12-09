#pragma once

#include "slave_spring_assist.hpp"

namespace surface_research
{
// Model-only: supplement A with a bounded difference between two spring
// responses having identical DC gain and different fast slopes. B keeps the
// existing bounded spring-force scaling. This is not a passivity guarantee.
inline std::array<double, 2> asymmetric_fast_assist(
  double base_a, double fast_a, double base_b)
{
  if (!std::isfinite(base_a) || !std::isfinite(fast_a) || !std::isfinite(base_b))
  {throw std::invalid_argument("Nonfinite asymmetric spring assistance input");}
  const double difference=fast_a-base_a;
  if (!std::isfinite(difference))
  {throw std::invalid_argument("Asymmetric spring difference overflow");}
  return {.08*std::tanh(difference/.08), slave_spring_assist(base_b)[1]};
}
}  // namespace surface_research
