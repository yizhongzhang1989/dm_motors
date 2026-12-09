import unittest
from onset_native_audit import receive_index, native_response


class ReceiveIndexTest(unittest.TestCase):
    def test_same_timestamp_different_frames_are_preserved(self):
        rows = [dict(ns=100, id=0, data=[axis, 0, 51, 81, 191, 249, 157, 64]) for axis in (1, 3)]
        rows.append(dict(ns=100, id=0, data=[2, 33, 103, 127, 247, 255, 25, 25]))
        for order in (rows, list(reversed(rows))):
            index = receive_index(order)
            self.assertEqual(len(index), 3)
            for axis in (1, 3):
                self.assertEqual(native_response(index, 100, axis, 1084094911)['data'][0], axis)

    def test_wrong_identity_and_payload_fail_closed(self):
        row = dict(ns=100, id=0, data=[1, 0, 51, 81, 0, 0, 128, 64])
        index = receive_index([row])
        for receive, axis, value in ((101, 1, 1082130432), (100, 3, 1082130432),
                                     (100, 1, 0), (100, 1, -1), (100, 1, 2**32)):
            with self.assertRaises(AssertionError): native_response(index, receive, axis, value)
        for field, value in (('id', 1), ('data', [1, 0, 51, 80, 0, 0, 128, 64])):
            modified = dict(row, **{field:value})
            with self.assertRaises(AssertionError): native_response(receive_index([modified]), 100, 1, 1082130432)

    def test_exact_duplicate_is_rejected(self):
        row = dict(ns=100, id=0, data=[1, 0, 51, 81, 0, 0, 128, 64])
        with self.assertRaises(AssertionError): receive_index([row, dict(row)])


if __name__ == '__main__': unittest.main()
