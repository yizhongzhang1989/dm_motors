#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
namespace surface_research
{
// Orthogonal projection of an already bounded local pair onto (1,-1).
// It removes nominal common torque, not delay/encoding errors or energy risk.
inline std::array<double,2> differential_projection(const std::array<double,2> & local)
{
  if(!std::isfinite(local[0])||!std::isfinite(local[1]))
  {throw std::invalid_argument("Nonfinite local pair for differential projection");}
  const double differential=.5*local[0]-.5*local[1];
  return {differential,-differential};
}
}
