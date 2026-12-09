"""Ten 0.5 Hz cycles for a bounded, model-screened free-motion experiment.

This module describes a waveform only; it cannot publish motor commands.
The 26 s duration, 1 s envelope ramps and 5 s stationary final segment match
the existing finite protocol. Hardware use requires a new actual-origin model
screen and its exact plan/monitor binding.
"""
import math

RAD_PER_CODE = 25. / 65535
AMPLITUDE = .027
FREQUENCY = .5
KP_CODE = 246


def position_offset(t):
    if not 1 <= t < 21:
        return 0.
    u = t - 1
    edge = min(u, 20 - u)
    envelope = 1. if edge >= 1. else .5 - .5 * math.cos(math.pi * edge)
    return AMPLITUDE * envelope * math.sin(2 * math.pi * FREQUENCY * u)


def code(anchor, index):
    value = position_offset(index / 500.) / RAD_PER_CODE
    return anchor + (math.floor(value + .5) if value >= 0 else -math.floor(-value + .5))


def cpp_expected():
    return '''inline unsigned position_code(size_t index)
{
  const double u=index/500.-1., pi=std::acos(-1.);
  const double edge=std::min(u,20.-u);
  const double env=edge>=1. ? 1. : .5-.5*std::cos(pi*std::max(0.,edge));
  const double offset=(u>=0. && u<20.) ? .027*env*std::sin(2*pi*.5*u) : 0.;
  return static_cast<unsigned>(anchor_code+std::llround(offset/(25./65535.)));
}
'''
