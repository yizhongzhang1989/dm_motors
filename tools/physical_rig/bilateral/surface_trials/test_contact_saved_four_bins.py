"""Saved four-bin proof retains the old raw-interval/observer consistency tests."""
import unittest
import test_contact_saved_persistence as inherited
from contact_release_four_bins import derive_witness
from contact_saved_four_bins import derive
from contact_saved_persistence import derive as old_derive
from contact_release_trigger import POSITION_BIN

_, inherited.Binding = derive_witness(inherited.base)
inherited.moving_event = derive(inherited.original_event)
SavedPersistenceTests = inherited.SavedPersistenceTests


class FourBinSavedTests(unittest.TestCase):
    def test_three_bins_rejected_for_each_axis(self):
        for axis in (1, 2, 3):
            v = inherited.fixture()
            event = v[0]['moving_release_event']
            rows = [r for r in v[3][axis] if
                    event['host_time']-.1 <= r['receive_time'] <= event['host_time']]
            sign = 1 if axis != 3 else -1
            rows[0]['position'] = rows[-1]['position']-sign*3*POSITION_BIN
            for report in (v[0]['c26'], v[1]['C26']):
                report['release_binding']['verified']['motion_persistence'][str(axis)]['delta_mrad'] = (
                    rows[-1]['position']-rows[0]['position'])*1000
            old_derive(inherited.original_event)(*v)
            with self.assertRaisesRegex(ValueError, 'four inward'):
                inherited.moving_event(*v)


if __name__ == '__main__':
    unittest.main()
