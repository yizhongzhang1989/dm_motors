import unittest
from ac_off_receipt import validate_receipt


class ReceiptTests(unittest.TestCase):
    def test_exact_acquisition_identity_and_deadline(self):
        row=dict(type='OFF_RECEIVED',client_id='a',release_trigger=10.,release_received=10.004)
        self.assertEqual(validate_receipt(row,'a',10.002,10.,10.006),10.004)
        for change in (dict(client_id='c'),dict(type='DONE'),dict(release_trigger=10.0001),
                       dict(release_received=10.001),dict(release_received=10.007),dict(release_received=float('nan'))):
            with self.assertRaises(ValueError):validate_receipt(dict(row,**change),'a',10.002,10.,10.006)
        with self.assertRaises(ValueError):validate_receipt(row,'a',10.002,10.,10.021)


if __name__=='__main__':unittest.main()
