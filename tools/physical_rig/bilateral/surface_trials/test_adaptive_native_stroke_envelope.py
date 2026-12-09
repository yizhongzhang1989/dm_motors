import math
import unittest
from adaptive_native_stroke_envelope import AdaptiveNativeStrokeEnvelope
from slow_stroke_takeup400 import Takeup400StrokeEnvelope


class EnvelopeTest(unittest.TestCase):
    def test_original_plan_and_native_geometry(self):
        for anchor in (1000, 57610, 58000):
            original = Takeup400StrokeEnvelope(anchor)
            adaptive = AdaptiveNativeStrokeEnvelope(anchor)
            rows = []
            for i in range(13001):
                old = original.target_at(i)
                target = dict(old, kp=(164+.5)*500/4095, kd=(327+.5)*5/4095)
                self.assertEqual(adaptive.target_at(i), target)
                old_codes = original.selected(i)
                self.assertEqual(adaptive.selected(i), (*old_codes[:2], 164, 327, old_codes[4]))
                self.assertTrue(adaptive.target_allowed(target, anchor))
                self.assertTrue(adaptive.wire_allowed(adaptive.selected(i), anchor))
                self.assertFalse(adaptive.wire_allowed((*old_codes[:2], 328, 128, old_codes[4]), anchor))
                rows.append(dict(target, time=i/500, axis=3))
            self.assertEqual(adaptive.validate_plan(rows)['rows'], 13001)
            rows[700]['position'] += 25/65535
            with self.assertRaises(ValueError):
                adaptive.validate_plan(rows)

    def test_ff_bounds_and_floor_quantization(self):
        envelope = AdaptiveNativeStrokeEnvelope(57610)
        for i in (0, 500, 700, 2500, 6500, 10500, 12999):
            base = envelope.target_at(i)
            fixed = envelope.selected(i)[:4]
            for j in range(1601):
                ff = -.4 + j*.0005
                if ff > .4:  # avoid a floating arithmetic endpoint beyond .4
                    ff = .4
                self.assertTrue(envelope.target_allowed(dict(base, torque=ff), 57610))
                code = int((ff+10)/20*4095)
                self.assertTrue(envelope.wire_allowed((*fixed, code), 57610))
            for ff in (-.400000001, .400000001, math.nan, math.inf):
                self.assertFalse(envelope.target_allowed(dict(base, torque=ff), 57610))
            for code in (envelope.minimum_ff_code-1, envelope.maximum_ff_code+1):
                self.assertFalse(envelope.wire_allowed((*fixed, code), 57610))
            for field in ('position', 'velocity', 'kp', 'kd'):
                self.assertFalse(envelope.target_allowed(dict(base, **{field: base[field]+.01}), 57610))
            for field in (1, 2, 3):
                bad = list(envelope.selected(i));bad[field] += 1
                self.assertFalse(envelope.wire_allowed(bad, 57610))
            self.assertFalse(envelope.target_allowed(base, 57611))
            self.assertFalse(envelope.wire_allowed(envelope.selected(i), 57611))


if __name__ == '__main__':
    unittest.main()
