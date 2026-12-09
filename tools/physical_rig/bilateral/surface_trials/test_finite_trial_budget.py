import unittest
from finite_trial_budget import check


class FiniteBudgetTest(unittest.TestCase):
    def setUp(self):
        self.bound = dict(source=26., active=32., stop=35., total=40.,
                          process=46., recorder=60., finish_reserve=7.,
                          broker=40., driver=60.)

    def test_current_26_second_contract(self):
        self.assertTrue(check(**self.bound)['passed'])

    def test_actual_46_second_admission_omission_rejected(self):
        long = dict(self.bound, source=46., active=52., stop=55., total=60.,
                    process=66., recorder=80.)
        with self.assertRaisesRegex(ValueError, 'broker or driver'):
            check(**long)

    def test_each_shortened_layer_rejected(self):
        for key, value in (('active', 30.), ('stop', 31.), ('total', 36.),
                           ('broker', 39.), ('driver', 39.), ('process', 39.),
                           ('recorder', 52.), ('source', float('nan'))):
            with self.subTest(key=key), self.assertRaises(ValueError):
                check(**dict(self.bound, **{key: value}))


if __name__ == '__main__':
    unittest.main()
