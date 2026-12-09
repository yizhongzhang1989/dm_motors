"""Finite 0.1 Hz, 0.12 rad C trajectory that is still moving at the 26 s withdrawal.

No motor I/O. Requires a separate 0.20 rad travel contract and >0.35 rad
clearance to both mapped surfaces; the prior 0.05 rad contract is incompatible. Unlike rate_stroke, there is no final ramp-down or five-second
position hold. The last planned position is retained until source NEUTRAL;
the established protocol then observes at least 100 ms of zero gains before
C disable, followed by five seconds with A/B still active.
"""
import math

RAD_PER_CODE = 25. / 65535
AMPLITUDE = .12
FREQUENCY = .1
PHASE_SECONDS = .25
KP_CODE = 246


def position_offset(t):
    if not 1 <= t <= 26:
        return 0.
    u = t - 1
    envelope = 1. if u >= 2. else .5-.5*math.cos(math.pi*u/2.)
    return AMPLITUDE*envelope*math.sin(2*math.pi*FREQUENCY*(u+PHASE_SECONDS))


def code(anchor, index):
    if not isinstance(index, int) or not 0 <= index <= 13000:
        raise ValueError('Index outside finite 26 s plan')
    value = position_offset(index/500.)/RAD_PER_CODE
    return anchor+(math.floor(value+.5) if value >= 0 else -math.floor(-value+.5))


def cpp_expected():
    return '''inline unsigned position_code(size_t index)
{
  const double u=index/500.-1., pi=std::acos(-1.);
  const double env=u>=2. ? 1. : .5-.5*std::cos(pi*std::max(0.,u)/2.);
  const double offset=(u>=0. && u<=25.) ? .12*env*std::sin(2*pi*.1*(u+.25)) : 0.;
  return static_cast<unsigned>(anchor_code+std::llround(offset/(25./65535.)));
}
'''
