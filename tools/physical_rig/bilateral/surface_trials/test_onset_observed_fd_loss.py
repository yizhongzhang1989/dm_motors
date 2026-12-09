import unittest
from onset_observed_fd_loss import ObservedFdLoss


class ObservedFdLossTests(unittest.TestCase):
    def test_existing_retry_cannot_release_first_observed_frame(self):
        loss = ObservedFdLoss()
        old = [{'requests': [{'axis': 1, 'at': 50, 'id': 3}]}]
        self.assertFalse(loss.inspect(1, 70, 100, old)[0])
        self.assertFalse(loss.inspect(1, 120, 130, old)[0])
        new = old+[{'requests': [{'axis': 1, 'at': 150, 'id': 6}]}]
        self.assertFalse(loss.inspect(1, 140, 180, new)[0])
        okay, evidence = loss.inspect(1, 170, 190, new)
        self.assertTrue(okay); self.assertEqual(evidence['release_request']['id'], 6)

    def test_each_axis_requires_its_own_later_request(self):
        loss = ObservedFdLoss()
        self.assertFalse(loss.inspect(1, 50, 100, [])[0])
        marks = [{'requests': [{'axis': 1, 'at': 110, 'id': 6}, {'axis': 3, 'at': 111, 'id': 8}]}]
        self.assertFalse(loss.inspect(3, 120, 130, marks)[0])
        self.assertTrue(loss.inspect(1, 120, 130, marks)[0])
        marks.append({'requests': [{'axis': 3, 'at': 160, 'id': 11}]})
        self.assertTrue(loss.inspect(3, 170, 190, marks)[0])


if __name__ == '__main__':
    unittest.main()
