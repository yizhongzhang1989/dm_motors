"""Pure request translation for the finite P66/D41 A/C reference probe.

This module neither publishes targets nor admits a hardware run. A uses the
selected broker's feedforward residual adapter; C uses the floor codec.
"""


def parameters(axis, codes):
    if type(axis) is not int or axis not in (1, 3):
        raise ValueError('The isolated-reference probe only permits A and C')
    if len(codes) != 5 or any(type(value) is not int for value in codes):
        raise ValueError('Five integer native codes required')
    position, velocity, stiffness, damping, feedforward = codes
    if not (0 <= position <= 65534 and velocity in (2047, 2048)
            and stiffness == 66 and damping == 41
            and feedforward in (2047, 2048)):
        raise ValueError('Outside the screened P66/D41 probe envelope')
    torque = (-10. + feedforward * 20. / 4095. if axis == 1
              else -10. + (feedforward + .5) * 20. / 4095.)
    return dict(mode=1, position=-12.5 + (position + .5) * 25. / 65535.,
                velocity=-50. + (velocity + .5) * 100. / 4095.,
                kp=(stiffness + .5) * 500. / 4095.,
                kd=(damping + .5) * 5. / 4095., torque=torque,
                velocity_limit=0., current_ratio=0.)
