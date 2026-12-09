"""Finite B P0 stationary startup input. Importing does not access hardware."""
DURATION = 1.2
NATIVE_D = 1.0
VELOCITY_BIN = 100.0 / 4095.0
POSITION_BIN = 25.0 / 65535.0


def plan_rows():
    # Native velocity zero encodes as 2047, i.e. -50/4095 rad/s.
    # Native FF2050 exactly cancels D1's resulting constant torque bias.
    # Keep a canonical zero requested FF at ARM and the final sentinel.
    return [dict(time=t, axis=2, position=0., velocity=0., kp=0.,
                 kd=(819.5)*5/4095,
                 torque=0. if code is None else (code+.5)*20/4095-10)
            for t,code in ((0.,None),(.002,2050),(DURATION,None))]


CONTRACT = dict(axis=2,duration=DURATION,kp=0.,native_kd=NATIVE_D,
                maximum_torque=.8,maximum_speed=.5,maximum_travel=.20,
                maximum_feedback_age=.020,maximum_feedback_gap=.020,
                preparation_timeout=.050,arm_to_go_timeout=.100,
                # This diagnostic has a stronger FD deadline than the general
                # 190ms ceiling: the low-friction mechanical screen needs it.
                stop_neutral_timeout=.100,stop_fd_timeout=.020,
                stop_reply_timeout=.050,disabled_tail=2.1,
                entry_clearance=.35,remaining_clearance=.15,
                stationary_position_span=2*POSITION_BIN,
                stationary_maximum_speed=VELOCITY_BIN)
