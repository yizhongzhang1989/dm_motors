import copy
import unittest

from contact_cycle_contract import check


class ContactCycleContractTests(unittest.TestCase):
    def setUp(self):
        self.parameters = dict(stiffness=20., spring_high_frequency_ratio=1., spring_transition_time=.5)
        self.geometry = dict(duration=26., load_windows=[[11., 14.], [17., 20.]],
                             source=dict(path='geometry.py', sha256='original'),
                             envelope=dict(positive_penetration_limit_rad=.05, opposite_face_reserve_rad=.15),
                             release_directions=dict(A=-1, B=-1, C=1))
        self.plan = dict(parameters=self.parameters.copy(), kind='positive_contact_cycle',
                         implemented_K_schedule=dict(requested_K=20., nominal_static_small_signal_K=20.,
                                                     nominal_high_frequency_K=20., transition_time=.5),
                         fixed_input_duration=26., load_windows=self.geometry['load_windows'],
                         geometry=self.geometry['source'], contact_envelope=self.geometry['envelope'],
                         moving_release=dict(directions=self.geometry['release_directions']),
                         normal_release_observation=5., hardware_admission=False,
                         stiffness_qualification=False,
                         loading=dict(physical_port_stiffness_qualified_by_two_levels=False))

    def test_consistent_contract_passes(self):
        self.assertTrue(check(self.plan, self.parameters, self.geometry)['passed'])

    def test_old_k1000_metadata_is_rejected(self):
        p = copy.deepcopy(self.plan)
        p['implemented_K_schedule'].update(requested_K=1000., nominal_static_small_signal_K=1000.,
                                           nominal_high_frequency_K=50., transition_time=1.5)
        with self.assertRaisesRegex(ValueError, 'requested_K'):
            check(p, self.parameters, self.geometry)

    def test_wrong_phase_geometry_parameters_and_prequalification_are_rejected(self):
        mutations = [
            ('kind', 'free_motion_moving_release'),
            ('parameters', dict(self.parameters, stiffness=200.)),
            ('contact_envelope', dict(positive_penetration_limit_rad=-.15, opposite_face_reserve_rad=.15)),
            ('geometry', dict(path='geometry.py', sha256='changed')),
            ('load_windows', [[24., 26.]]),
            ('fixed_input_duration', 30.),
            ('normal_release_observation', 1.),
            ('moving_release', dict(directions=dict(A=1, B=1, C=-1))),
            ('stiffness_qualification', True),
            ('hardware_admission', True),
        ]
        for key, value in mutations:
            with self.subTest(key=key):
                p = copy.deepcopy(self.plan)
                p[key] = value
                with self.assertRaises(ValueError):
                    check(p, self.parameters, self.geometry)

    def test_nonfinite_schedule_is_rejected(self):
        for value in (float('nan'), float('inf'), True, '20'):
            p = copy.deepcopy(self.plan)
            p['implemented_K_schedule']['requested_K'] = value
            with self.assertRaises(ValueError):
                check(p, self.parameters, self.geometry)


if __name__ == '__main__':
    unittest.main()
