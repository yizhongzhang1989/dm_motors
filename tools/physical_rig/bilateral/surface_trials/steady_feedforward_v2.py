"""Finite loading-actuator input, not a bilateral-controller compensation.

C follows a .020 rad/s reversal plan, with optional predeclared feedforward
following its requested velocity. Both position and feedforward ramp at each
reversal. The .20 rad travel and complete native .8 Nm gates still apply.
Only 0, 31 or 61 FF codes are admitted for offline comparisons; no motor I/O.
"""
import math

RAD_PER_CODE = 25./65535
TORQUE_PER_CODE = 20./4095
KP_CODE = 82
PLATEAUS = ((3., 8., .020), (12., 17., -.020), (21., 26., .020))


def checked_time(t):
    if not math.isfinite(t) or not 0 <= t <= 26:
        raise ValueError('Time outside finite plan')
    return t


def position_offset(t):
    checked_time(t)
    if t <= 1:
        return .010*t*t
    if t <= 8:
        return .010+.020*(t-1)
    if t <= 10:
        u = t-8
        return .150+.020*u-.010*u*u
    if t <= 17:
        return .150-.020*(t-10)
    if t <= 19:
        u = t-17
        return .010-.020*u+.010*u*u
    return .010+.020*(t-19)


def rate_fraction(t):
    checked_time(t)
    if t <= 1: return t
    if t <= 8: return 1.
    if t <= 10: return 9.-t
    if t <= 17: return -1.
    if t <= 19: return t-18.
    return 1.


def checked_index(index):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Index outside finite 26 s plan')


def checked_peak(peak_code):
    if type(peak_code) is not int or peak_code not in (0, 31, 61):
        raise ValueError('Unselected loading feedforward')


def code(anchor, index):
    checked_index(index)
    return anchor+math.floor(position_offset(index/500.)/RAD_PER_CODE+.5)


def torque_code(index, peak_code):
    checked_index(index); checked_peak(peak_code)
    return 2047+math.floor(peak_code*rate_fraction(index/500.)+.5)


def torque_request(index, peak_code):
    return (torque_code(index, peak_code)-2047)*TORQUE_PER_CODE


def cpp_expected(peak_code):
    checked_peak(peak_code)
    return '''inline unsigned position_code(size_t index)
{
  const double t=index/500.; double q;
  if(t<=1.) q=.010*t*t;
  else if(t<=8.) q=.010+.020*(t-1.);
  else if(t<=10.) {const double u=t-8.;q=.150+.020*u-.010*u*u;}
  else if(t<=17.) q=.150-.020*(t-10.);
  else if(t<=19.) {const double u=t-17.;q=.010-.020*u+.010*u*u;}
  else q=.010+.020*(t-19.);
  return static_cast<unsigned>(anchor_code+std::llround(q/(25./65535.)));
}
inline unsigned loading_torque_code(size_t index)
{
  const double t=index/500.; double rate;
  if(t<=1.) rate=t;
  else if(t<=8.) rate=1.;
  else if(t<=10.) rate=9.-t;
  else if(t<=17.) rate=-1.;
  else if(t<=19.) rate=t-18.;
  else rate=1.;
  return 2047+static_cast<long>(std::floor(PEAK_CODE*rate+.5));
}
inline double loading_torque_request(size_t index)
{return (static_cast<long>(loading_torque_code(index))-2047)*(20./4095.);}
'''.replace('PEAK_CODE', str(peak_code)+'.')
