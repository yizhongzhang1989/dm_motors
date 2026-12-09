"""One finite 0.05 rad/s bidirectional loader waveform, without motor I/O.

The controller and spatial/effort boundaries are unchanged. Loader motion is
an input request; achieved A/B motion and lightness need separate evidence.
"""
from free_speed_sweep import finite, integrated_edge, leg_position
from free_long_slow import (
    POSITION_BIN, LOWER, UPPER, P_CODE, DURATION, TRAVEL, RESERVE, EDGE,
    position_bounds, check_position, entry as prior_entry,
)

D_CODE = 1638
LEGS = ((1., 6., -.05), (8., 6., .05), (15., 6., -.05))
FINAL_START, FINAL_RATE = 25., -.05
C_RELEASE_DIRECTION = -1
PHASES = (0., 1., 7., 8., 14., 15., 21., 25., 26.)
MOTION_WINDOWS = ((1.5, 6.5, -.05), (8.5, 13.5, .05), (15.5, 20.5, -.05))
PLATEAU_WINDOWS = ((21.5, 23.), (23.25, 24.75))
FINAL_CLEARANCE_WINDOW = (24., 25.5)
MIN_FREE_CLEARANCE = RESERVE
MOVING_RELEASE_WINDOW = .5
MIN_DISPLACEMENT, MAX_DISPLACEMENT = -.33125, 0.
NOMINAL_SPEED_MAX = .05


def displacement(t):
    if not finite(t) or not 0 <= t <= DURATION:
        raise ValueError('Outside finite bidirectional input')
    result = sum(leg_position(t-start, duration, rate)
                 for start, duration, rate in LEGS)
    elapsed = t-FINAL_START
    if elapsed > 0:
        result += FINAL_RATE*(EDGE*integrated_edge(elapsed/EDGE)
                              if elapsed < EDGE else elapsed-EDGE/2)
    return result


def target_at(index, anchor):
    if type(index) is not int or not 0 <= index <= 13000:
        raise ValueError('Exact finite 500 Hz index required')
    if type(anchor) is not int or not 0 <= anchor <= 65535:
        raise ValueError('Native anchor required')
    code = anchor+round(displacement(index/500.)/POSITION_BIN)
    if not 0 <= code < 65535:
        raise ValueError('Native position range exceeded')
    return dict(mode=1, position=-12.5+(code+.5)*POSITION_BIN, velocity=0.,
                kp=(P_CODE+.5)*500/4095, kd=(D_CODE+.5)*5/4095, torque=0.)


def entry(positions):
    result = prior_entry(positions)
    result.update(commanded_C_extrema=[MIN_DISPLACEMENT, MAX_DISPLACEMENT],
                  nominal_command_speed_max=NOMINAL_SPEED_MAX)
    return result
