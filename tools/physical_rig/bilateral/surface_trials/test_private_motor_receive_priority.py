import copy
import unittest

from private_motor_receive_priority import motor_receive_priority


def selected(cpu):
    return {i: dict(role=r, priority=p, cpu=cpu)
            for i, (r, p) in enumerate(
                [('main', 3), ('SHM', 2), ('onset-target', 4),
                 ('onset-control', 5)], 100)}


class ReceivePriorityTest(unittest.TestCase):
    def test_only_receiver_changes_and_control_stays_higher(self):
        for role, cpu in [('A', 13), ('C', 14)]:
            before = selected(cpu)
            original = copy.deepcopy(before)
            after = motor_receive_priority(role, before)
            self.assertEqual(before, original)
            self.assertEqual(after[101]['priority'], 4)
            self.assertLess(after[101]['priority'], after[103]['priority'])
            after[101]['priority'] = 2
            self.assertEqual(after, original)

    def test_broker_and_world_unchanged(self):
        for role, cpu in [('broker', 11), ('world', 10)]:
            before = {123: dict(role='SHM', priority=2, cpu=cpu)}
            after = motor_receive_priority(role, before)
            self.assertEqual(after, before)
            after[123]['priority'] = 99
            self.assertEqual(before[123]['priority'], 2)

    def test_rejects_wrong_role_cpu_and_already_changed_priority(self):
        with self.assertRaises(ValueError):
            motor_receive_priority('physical_A', selected(13))
        with self.assertRaises(ValueError):
            motor_receive_priority('A', selected(0))
        for tid in selected(13):
            value = selected(13)
            value[tid]['priority'] += 1
            with self.assertRaises(ValueError):
                motor_receive_priority('A', value)

    def test_rejects_missing_duplicate_or_unbound_thread(self):
        value = selected(13)
        del value[100]
        with self.assertRaises(ValueError):
            motor_receive_priority('A', value)
        value = selected(13)
        value[100] = copy.deepcopy(value[101])
        with self.assertRaises(ValueError):
            motor_receive_priority('A', value)
        for bad in [0, -1, True, '100']:
            value = selected(13)
            value[bad] = value.pop(100)
            with self.assertRaises(ValueError):
                motor_receive_priority('A', value)
        value = selected(13)
        value[101]['unbound'] = True
        with self.assertRaises(ValueError):
            motor_receive_priority('A', value)


if __name__ == '__main__':
    unittest.main()
