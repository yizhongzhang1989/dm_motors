"""Full MIT torque estimate using native position from one feedback packet.

This is a command estimate, not shaft torque or the internal velocity signal.
The caller owns raw-packet identity, freshness and latest-command chronology.
Unwrapped joint position must never be substituted for native_position.
"""
import math


def estimate_native_torque(command, native_position, joint_velocity, direction):
    if len(command) != 5 or type(direction) not in (int, float) or direction not in (-1, 1):
        raise ValueError('Five native MIT fields and an exact mapping direction required')
    values = (*command, native_position, joint_velocity)
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
        raise ValueError('Finite numeric native tuple and same-packet feedback required')
    p, v, kp, kd, feedforward = command
    if not (-12.5 <= native_position <= 12.5 and -12.5 <= p <= 12.5 and
            -50 <= v <= 50 and 0 <= kp <= 500 and 0 <= kd <= 5 and
            -10 <= feedforward <= 10):
        raise ValueError('Native tuple or position outside the fixed MIT mapping')
    return kp*(p-native_position)+kd*(v-direction*joint_velocity)+feedforward
