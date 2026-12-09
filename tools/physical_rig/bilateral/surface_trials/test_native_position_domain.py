import math
import unittest
from native_position_domain import require_position_domain, require_model_position_binding


class DomainTest(unittest.TestCase):
    def test_actual_B410_multiturn_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'RID80 outside'):
            require_position_domain(82*500/4095, -334.1900939941406, -9.184977492942702)
        require_position_domain(0., -334.1900939941406, -9.184977492942702)

    def test_wrapped_agreement_never_grants_P_domain(self):
        period=25*65536/65535
        for turn in (-20, -13, -1, 1, 13, 20):
            motor=1.+turn*period
            compact=(motor+12.5)%period-12.5
            self.assertAlmostEqual(compact, 1.)
            with self.assertRaises(ValueError):
                require_position_domain(10., motor, compact)

    def test_local_zero_model_is_not_equivalent_with_P(self):
        with self.assertRaises(ValueError):
            require_model_position_binding(10., -334.4278832026184, 0.)
        require_model_position_binding(0., -334.4278832026184, 0.)
        require_model_position_binding(10., 5.626923561096191, 5.626923561096191)

    def test_in_domain_native_positions_and_disagreement(self):
        require_position_domain(40., 5.626923561096191, 5.626955062180514)
        require_position_domain(40., 8.556770324707031, 8.556687266346227)
        with self.assertRaises(ValueError):
            require_position_domain(10., 5., 5.01)

    def test_nonfinite_or_invalid_inputs_rejected(self):
        for values in [(math.nan,0.,0.),(10.,math.inf,0.),(10.,0.,13.),(-1.,0.,0.),(True,0.,0.)]:
            with self.assertRaises(ValueError):
                require_position_domain(*values)


if __name__ == '__main__':
    unittest.main()
