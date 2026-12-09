"""Generate a quantized, smooth, balanced position stroke for the C input on the master side (model first)."""
import math
RAD_PER_CODE=25./65535
AMPLITUDE=.027
DURATION=26.
FREQUENCY=1/10.
RAMP=1.
KP_CODE=380


def position_offset(t):
    if t<1 or t>=21:return 0.
    u=t-1
    edge=min(u,20-u)
    envelope=1. if edge>=RAMP else .5-.5*math.cos(math.pi*max(0.,edge)/RAMP)
    return AMPLITUDE*envelope*math.sin(2*math.pi*FREQUENCY*u)


def code(anchor,i):
    v=position_offset(i/500.)/RAD_PER_CODE
    return anchor+(int(math.floor(v+.5)) if v>=0 else -int(math.floor(-v+.5)))


def cpp_expected():
    return '''inline unsigned position_code(size_t index)
{
  const double u=index/500.-1., pi=std::acos(-1.);
  const double edge=std::min(u,20.-u);
  const double env=edge>=1. ? 1. : .5-.5*std::cos(pi*std::max(0.,edge));
  const double offset=(u>=0. && u<20.) ? .027*env*std::sin(2*pi*.1*u) : 0.;
  return static_cast<unsigned>(anchor_code+std::llround(offset/(25./65535.)));
}
'''
