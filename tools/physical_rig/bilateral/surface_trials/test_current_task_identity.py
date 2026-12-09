import copy
import unittest

from current_task_identity import bind, check


class CurrentIdentityTest(unittest.TestCase):
    def setUp(self):
        self.manifest = dict(trial='AB768', phase_directory='/tmp/phase768',
                             task_directory='/tmp/task768',
                             hardware_directory='/tmp/AB768-preparation002')
        self.initial = dict(hardware_directory='/tmp/AB768-preparation002-preparation002',
                            previous=dict(path='/tmp/AB767-preparation002', sha256='historical'),
                            base_parameters=dict(path='/tmp/phase767/PARAMETERS.json', sha256='old'))

    def test_exact_binding_is_idempotent_and_preserves_history(self):
        old = copy.deepcopy(self.initial)
        first = bind(self.initial, self.manifest)
        self.assertEqual(bind(first, self.manifest), first)
        self.assertEqual(self.initial, old)
        self.assertIs(first['previous'], self.initial['previous'])
        self.assertIs(first['base_parameters'], self.initial['base_parameters'])
        self.assertTrue(check(first, self.manifest)['passed'])

    def test_reject_stale_current_field(self):
        bound = bind(self.initial, self.manifest)
        for key in ('phase_directory', 'task_directory', 'hardware_directory', 'expected_trial'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                check(dict(bound, **{key: 'stale'}), self.manifest)

    def test_actual_readback_path_must_match(self):
        bound = bind(self.initial, self.manifest)
        self.assertTrue(check(bound, self.manifest,
                              timing_trace_file='/tmp/AB768-preparation002/controller-timing.csv')['passed'])
        with self.assertRaises(ValueError):
            check(bound, self.manifest, timing_trace_file='/tmp/AB767/controller-timing.csv')

    def test_reject_missing_relative_overlapping_or_wrong_trial(self):
        for changes in (dict(trial='AB767/../AB768'), dict(phase_directory=None),
                        dict(task_directory='relative'), dict(task_directory='/tmp/phase768')):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                bind(self.initial, dict(self.manifest, **changes))


if __name__ == '__main__':
    unittest.main()
