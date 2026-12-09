import math
import unittest
from native_packet_torque import estimate_native_torque as estimate


class NativePositionTest(unittest.TestCase):
    def test_wrapped_position_with_nonzero_gain(self):
        native = -9.42263675898375
        absolute = -334.4278832026184
        command = (native+.02, 0., 10., .6, .01)
        self.assertAlmostEqual(estimate(command, native, .05, 1), .18)
        self.assertGreater(abs(command[2]*(command[0]-absolute)), 3000.)
        with self.assertRaises(ValueError):
            estimate(command, absolute, .05, 1)

    def test_zero_P_history_is_algebraically_unchanged(self):
        for velocity in (-.2, -.012210012210012167, 0., .2):
            for native in (-12.5, -9.42, 0., 12.5):
                command = (0., -.012210012210012167, 0., 1., .2)
                self.assertEqual(estimate(command, native, velocity, 1),
                                 command[3]*(command[1]-velocity)+command[4])

    def test_native_velocity_sign(self):
        command = (-9., -.1, 10., .6, .02)
        self.assertAlmostEqual(estimate(command, -9.01, .05, -1), .09)

    def test_full_gain_and_feedforward_are_retained(self):
        self.assertAlmostEqual(estimate((.01, .2, 20., .6, .15), 0., .1, 1), .41)
        self.assertGreater(estimate((.1, 0., 20., 1., 0.), 0., 0., 1), .8)

    def test_invalid_native_values_rejected(self):
        for position in (math.nan, math.inf, -334., 12.6, True):
            with self.assertRaises(ValueError):
                estimate((0., 0., 0., 1., 0.), position, 0., 1)
        for direction in (True, 0, .5, math.nan):
            with self.assertRaises(ValueError):
                estimate((0., 0., 0., 1., 0.), 0., 0., direction)
        for command in ((0.,)*4, (0., 0., math.nan, 1., 0.), (0., 0., 0., 6., 0.)):
            with self.assertRaises(ValueError):
                estimate(command, 0., 0., 1)


if __name__ == '__main__':
    unittest.main()
