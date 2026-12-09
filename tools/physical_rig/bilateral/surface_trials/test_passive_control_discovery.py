import types
import unittest

from passive_control_discovery import evaluate, expected_readers


class PassiveControlDiscoveryTest(unittest.TestCase):
    def setUp(self):
        self.expected = expected_readers(1, 11, 22, 33)
        self.rows = [types.SimpleNamespace(
            node_namespace=ns, node_name=name,
            topic_type='dm_motor_interfaces/msg/MotorRequest')
            for ns, name in self.expected]

    def test_all_owned_readers_must_match(self):
        self.assertTrue(evaluate(self.rows, 4, self.expected))
        self.assertFalse(evaluate(self.rows, 3, self.expected))
        for missing in range(4):
            self.assertFalse(evaluate(self.rows[:missing] + self.rows[missing + 1:],
                                      4, self.expected))

    def test_foreign_and_duplicate_readers_cannot_substitute(self):
        foreign = types.SimpleNamespace(
            node_namespace='/', node_name='foreign',
            topic_type='dm_motor_interfaces/msg/MotorRequest')
        self.assertFalse(evaluate(self.rows[:-1] + [foreign], 4, self.expected))
        self.assertFalse(evaluate(self.rows + [self.rows[-1]], 5, self.expected))

    def test_wrong_type_and_reused_process_identity_rejected(self):
        self.rows[-1].topic_type = 'std_msgs/msg/String'
        self.assertFalse(evaluate(self.rows, 4, self.expected))
        with self.assertRaises(ValueError):
            expected_readers(1, 11, 11, 33)


if __name__ == '__main__':
    unittest.main()
