"""Frozen native211 A/C frequency diagnostic; no motor or ROS I/O.

This input is separate from bilateral control. Its model safety result does
not qualify moving release, unloaded effort, or contact performance.
"""
import math

ANCHOR = 54254
FREQUENCY = 67
RATE = 500
A_END = 15750
C_END = 13000
A_D, A_BASE_FF = 409, 2049
C_P, C_D = 164, 82


def index_required(axis, index):
    if type(axis) is not int or axis not in (1, 3):
        raise ValueError('Only A/C diagnostic axes')
    end = A_END if axis == 1 else C_END
    if type(index) is not int or not 0 <= index <= end:
        raise ValueError('Complete finite 500 Hz grid required')


def a_delta(index):
    index_required(1, index)
    if index < 500 or index > 13000:
        return 0
    if index < 1000:
        return math.floor(30*(1-math.cos(math.pi*(index-500)/500))+.5)
    if index < 12850:
        return 60
    return math.floor(30*(1+math.cos(math.pi*(index-12850)/150))+.5)


def c_delta(index):
    index_required(3, index)
    if not 12700 <= index <= 12825:
        return 0
    t = (index-12700)/500
    edge, duration = .025, .25
    envelope = (.5*(1-math.cos(math.pi*t/edge)) if t < edge else
                .5*(1-math.cos(math.pi*(duration-t)/edge))
                if t > duration-edge else 1.)
    return math.floor(40*envelope*math.sin(2*math.pi*FREQUENCY*t)+.5)


def codes_at(axis, index):
    index_required(axis, index)
    if axis == 1:
        return 32767, 2047, 0, A_D, A_BASE_FF+a_delta(index)
    return ANCHOR, 2047, C_P, C_D, 2047+c_delta(index)


def target_at(axis, index):
    p, v, k, d, f = codes_at(axis, index)
    return dict(mode=1, position=0. if axis == 1 else (p+.5)*25/65535-12.5,
                velocity=0., kp=0. if k == 0 else (k+.5)*500/4095,
                kd=(d+.5)*5/4095,
                torque=(f+.5)*20/4095-10 if axis == 1 else (f-2047)*(20/4095))


def encode(target):
    """Independent integer conversion, including deliberately nonzero zero bins."""
    fields = [('position', -12.5, 12.5, 65535), ('velocity', -50, 50, 4095),
              ('kp', 0, 500, 4095), ('kd', 0, 5, 4095), ('torque', -10, 10, 4095)]
    out = []
    for key, lo, hi, maximum in fields:
        value = target[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError('Finite in-range MIT fields required')
        out.append(int((value-lo)*maximum/(hi-lo)))
    return tuple(out)


def raw_hex(codes):
    p, v, k, d, f = codes
    return bytes((p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (k >> 8),
                  k & 255, d >> 4, ((d & 15) << 4) | (f >> 8), f & 255)).hex()


def validate_plan(rows, axis):
    index_required(axis, 0)
    end = A_END if axis == 1 else C_END
    if len(rows) != end+1:
        raise ValueError('Missing or additional diagnostic knots')
    for i, row in enumerate(rows):
        expected = target_at(axis, i)
        if set(row) != {'time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque'}:
            raise ValueError('Unexpected plan fields')
        if str(row['axis']) != str(axis) or float(row['time']) != i/RATE:
            raise ValueError('Wrong axis or nonuniform time grid')
        if any(float(row[key]) != expected[key] for key in expected if key != 'mode'):
            raise ValueError('Plan differs from frozen diagnostic')
        if encode(expected) != codes_at(axis, i):
            raise ValueError('MIT quantization differs from selected input')
    return dict(axis=axis, knots=len(rows), duration=end/RATE,
                first_codes=codes_at(axis, 0), final_codes=codes_at(axis, end))


def metadata():
    return dict(A_native_D_code=A_D, A_native_D_decoded=A_D*5/4095,
                A_FF_baseline_code=A_BASE_FF, A_FF_preload_increment_codes=60,
                A_FF_variable=True, C_native_P_code=C_P, C_native_D_code=C_D,
                C_anchor=ANCHOR, C_tone_frequency_hz=FREQUENCY,
                C_tone_amplitude_codes=40, A_unloaded_lead_s=.016,
                obsolete_model_fields=['A_native_D', 'A_native_FF_code'],
                scope='Independent native diagnostic only; no bilateral usability qualification')
