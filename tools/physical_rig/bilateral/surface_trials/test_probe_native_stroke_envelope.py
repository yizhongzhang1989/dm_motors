import unittest
from probe_native_stroke_envelope import ProbeNativeStrokeEnvelope, ProbeNativePhaseGuard


class ProbeEnvelopeTests(unittest.TestCase):
    def test_original_plan_and_explicit_p0_bounds(self):
        env = ProbeNativeStrokeEnvelope(60630)
        for index in (0, 500, 750, 2500, 6500, 11500, 12999):
            codes = list(env.selected(index))
            self.assertTrue(env.wire_allowed(codes, env.anchor))
            codes[2] = 0
            self.assertTrue(env.wire_allowed(codes, env.anchor))
            for field, value in ((1, 2048), (2, 1), (3, 326), (4, env.maximum_ff_code + 1)):
                wrong = codes.copy(); wrong[field] = value
                self.assertFalse(env.wire_allowed(wrong, env.anchor))
            self.assertFalse(env.wire_allowed(codes, env.anchor + 1))
        target = env.target_at(800)  # Original envelope API takes 2ms sample indices.
        self.assertTrue(env.target_allowed(target, env.anchor))
        target = dict(target, kp=0., torque=.38)
        self.assertTrue(env.target_allowed(target, env.anchor))
        self.assertFalse(env.target_allowed(dict(target, torque=.400001), env.anchor))
        self.assertFalse(env.target_allowed(dict(target, position=float('nan')), env.anchor))

    def test_no_p0_before_started_and_no_return_to_p164(self):
        gate = ProbeNativePhaseGuard()
        self.assertTrue(gate.observe(164, 10., None))
        self.assertFalse(gate.observe(0, 10., None))
        self.assertFalse(gate.observe(0, 11.499, 10.))
        self.assertTrue(gate.observe(0, 11.5, 10.))
        self.assertFalse(gate.observe(164, 11.501, 10.))
        self.assertTrue(gate.observe(0, 11.502, 10.))
        self.assertFalse(gate.observe(0, 11.501, 10.))
        self.assertFalse(gate.observe(0, 36., 10.))

    def test_first_observation_bound_and_rejected_call_rollback(self):
        gate = ProbeNativePhaseGuard()
        self.assertFalse(gate.observe(0, 14.55, 10.))
        self.assertTrue(gate.observe(164, 11., 10.))
        self.assertTrue(gate.observe(0, 14.549, 10.))
        self.assertTrue(gate.observe(0, 35.999, 10.))
        self.assertFalse(gate.observe(True, 35.999, 10.))


if __name__ == '__main__':
    unittest.main()
