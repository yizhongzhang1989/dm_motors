import unittest
from dataclasses import replace
import numpy as np
from current_free_b_dynamics import Parameters, cycle, spectrum


class CurrentFreeBDynamicsTest(unittest.TestCase):
    def test_continuous_no_delay_limit(self):
        p = Parameters(.00345, .0315, 0., 0., 0., 0., 0., 0., own_tau=0.)
        roots = np.roots([p.inertia, p.viscous_friction+p.native_d+p.own_d,
                          p.spring_slope])
        expected = max(roots.real)
        errors = []
        for period in (.0005, .00025):
            pp = replace(p, host_period=period)
            m, _ = cycle(pp)
            result = spectrum(m, period)
            self.assertLess(result['eigenvector_residual'], 1e-9)
            errors.append(abs(result['growth_per_s']-expected))
        self.assertLess(errors[1], errors[0])
        self.assertLess(errors[1]/abs(expected), .025)

    def test_free_translation_has_neutral_position_mode(self):
        p = Parameters(.00345, .0315, .0033, .001, .0015, .001,
                       .002, .002, spring_slope=0.)
        m, _ = cycle(p)
        self.assertLess(min(abs(np.linalg.eigvals(m)-1)), 1e-10)

    def test_invalid_clock_and_branch(self):
        p = Parameters(.00345, .0315, .0033, .001, .0015, .001, .002, .002)
        for bad in [replace(p, native_d=-1), replace(p, brake_slope=.1),
                    replace(p, inertia=0), replace(p, host_period=.00201)]:
            with self.assertRaises(ValueError):
                cycle(bad)


if __name__ == '__main__':
    unittest.main()
