"""Finite 26 s C position plan with three seven-second constant-rate segments.

No motor I/O. Requires the explicit .20 rad travel contract and current surface
clearance admission. Position remains in [0,.176] rad relative to the anchor;
withdrawal occurs while the requested rate is +.022 rad/s. Actual motion must
be measured independently, including any friction-induced pauses.
"""
import math

RAD_PER_CODE = 25./65535
KP_CODE = 82
PLATEAUS = ((3., 8., .022), (12., 17., -.022), (21., 26., .022))


def position_offset(t):
    if not math.isfinite(t) or not 0 <= t <= 26:
        raise ValueError('Time outside finite plan')
    if t <= 1:
        return .011*t*t
    if t <= 8:
        return .011+.022*(t-1)
    if t <= 10:
        u = t-8
        return .165+.022*u-.011*u*u
    if t <= 17:
        return .165-.022*(t-10)
    if t <= 19:
        u = t-17
        return .011-.022*u+.011*u*u
    return .011+.022*(t-19)


def code(anchor, index):
    if not isinstance(index, int) or not 0 <= index <= 13000:
        raise ValueError('Index outside finite 26 s plan')
    return anchor+math.floor(position_offset(index/500.)/RAD_PER_CODE+.5)


def cpp_expected():
    return '''inline unsigned position_code(size_t index)
{
  const double t=index/500.; double q;
  if(t<=1.) q=.011*t*t;
  else if(t<=8.) q=.011+.022*(t-1.);
  else if(t<=10.) {const double u=t-8.;q=.165+.022*u-.011*u*u;}
  else if(t<=17.) q=.165-.022*(t-10.);
  else if(t<=19.) {const double u=t-17.;q=.011-.022*u+.011*u*u;}
  else q=.011+.022*(t-19.);
  return static_cast<unsigned>(anchor_code+std::llround(q/(25./65535.)));
}
'''
