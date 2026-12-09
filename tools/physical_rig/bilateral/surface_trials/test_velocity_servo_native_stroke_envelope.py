import unittest
from velocity_servo_native_stroke_envelope import VelocityServoNativeStrokeEnvelope


class VelocityEnvelopeTests(unittest.TestCase):
    def test_preload_bound_does_not_expand_with_servo_bound(self):
        env = VelocityServoNativeStrokeEnvelope(61030)
        for index in (0, 500, 750, 2500, 6500, 11500, 12999):
            target = env.target_at(index)
            original = list(env.selected(index))
            self.assertTrue(env.target_allowed(target, env.anchor))
            self.assertTrue(env.wire_allowed(original, env.anchor))
            for torque in (-.6, -.400001, .400001, .6):
                self.assertFalse(env.target_allowed(dict(target, torque=torque), env.anchor))
                self.assertTrue(env.target_allowed(dict(target, kp=0., torque=torque), env.anchor))
            for code in (env.servo_minimum_ff_code, env.minimum_ff_code-1,
                         env.maximum_ff_code+1, env.servo_maximum_ff_code):
                candidate = original.copy(); candidate[4] = code
                self.assertFalse(env.wire_allowed(candidate, env.anchor))
                candidate[2] = 0
                self.assertTrue(env.wire_allowed(candidate, env.anchor))
            for code in (env.servo_minimum_ff_code-1, env.servo_maximum_ff_code+1):
                candidate = original.copy(); candidate[2] = 0; candidate[4] = code
                self.assertFalse(env.wire_allowed(candidate, env.anchor))

    def test_servo_rejects_changed_coordinates_and_native_gains(self):
        env = VelocityServoNativeStrokeEnvelope(61030)
        target = dict(env.target_at(800), kp=0., torque=.6)
        self.assertTrue(env.target_allowed(target, env.anchor))
        for key, value in [('torque', .60000001), ('torque', -.60000001),
                           ('velocity', .001), ('kp', .001), ('kd', .5),
                           ('position', float('nan')), ('mode', True)]:
            self.assertFalse(env.target_allowed(dict(target, **{key:value}), env.anchor))
        self.assertFalse(env.target_allowed(target, env.anchor+1))
        codes = list(env.selected(800)); codes[2] = 0; codes[4] = env.servo_maximum_ff_code
        for field, value in [(1, 2048), (2, 1), (3, 328)]:
            wrong = codes.copy(); wrong[field] = value
            self.assertFalse(env.wire_allowed(wrong, env.anchor))


if __name__ == '__main__':
    unittest.main()
