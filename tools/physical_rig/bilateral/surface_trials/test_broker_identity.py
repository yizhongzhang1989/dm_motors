import itertools
import unittest

from broker_identity import clients_match


class BrokerIdentityTests(unittest.TestCase):
    expected = [dict(axis=a, name=f'/motor_{a}/motor_controller', token=f't{a}')
                for a in (1, 2, 3)]

    def row(self, indices=(0, 1, 2)):
        return {key: [self.expected[i][field] for i in indices]
                for key, field in [('client_names', 'name'), ('client_tokens', 'token')]}

    def test_all_registration_orders_preserve_identity(self):
        for order in itertools.permutations(range(3)):
            with self.subTest(order=order):
                self.assertTrue(clients_match(self.row(order), self.expected))

    def test_swapped_tokens_rejected(self):
        row = self.row()
        row['client_tokens'][1:] = reversed(row['client_tokens'][1:])
        self.assertFalse(clients_match(row, self.expected))

    def test_missing_extra_and_duplicate_clients_rejected(self):
        for indices in [(0, 1), (0, 1, 2, 2), (0, 1, 1)]:
            with self.subTest(indices=indices):
                self.assertFalse(clients_match(self.row(indices), self.expected))

    def test_stale_unknown_and_duplicate_tokens_rejected(self):
        for token in ['t_old', 't_foreign', 't1', '']:
            row = self.row()
            row['client_tokens'][1] = token
            self.assertFalse(clients_match(row, self.expected))

    def test_mismatched_array_lengths_rejected(self):
        row = self.row()
        row['client_tokens'].pop()
        self.assertFalse(clients_match(row, self.expected))


if __name__ == '__main__':
    unittest.main()
