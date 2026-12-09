import math
import unittest

from held_contact_entry import POSITION_BIN, assess


class HeldEntryTests(unittest.TestCase):
    face = -328.99126610741183
    region = [-328.9929827473862, -328.98993094300687]

    def check_position(self, q):
        return assess(q, native_loaded_region=self.region,
                      nominal_positive_face=self.face)

    def test_existing_entries_distinguish_safety_domain_from_contact_setup(self):
        for gap, expected in [(0.0010892450887354244, True),
                              (0.0005246640725431462, True),
                              (0.004339361338168146, False),
                              (0.006, False)]:
            result = self.check_position(self.face-gap)
            self.assertEqual(result['geometry_ready'], expected)
            self.assertFalse(result['contact_proven'])
            self.assertFalse(result['hardware_admission'])

    def test_one_code_reserve_on_both_boundaries(self):
        result = self.check_position(self.face-0.001)
        lower, upper = result['allowed_absolute_entry']
        self.assertTrue(self.check_position(lower)['geometry_ready'])
        self.assertTrue(self.check_position(upper)['geometry_ready'])
        self.assertFalse(self.check_position(math.nextafter(lower, -math.inf))['geometry_ready'])
        self.assertFalse(self.check_position(math.nextafter(upper, math.inf))['geometry_ready'])

    def test_no_contact_permission_at_nominal_face_or_inside(self):
        for q in (self.face, self.face+POSITION_BIN):
            self.assertFalse(self.check_position(q)['geometry_ready'])

    def test_nonfinite_and_non_numeric_coordinates_rejected(self):
        for q in (math.nan, math.inf, -math.inf, True, '0'):
            with self.assertRaises(ValueError):
                self.check_position(q)

    def test_invalid_or_too_narrow_independent_region_rejected(self):
        for region in ([self.face+1, self.face+2], list(reversed(self.region)),
                       [self.face-POSITION_BIN/2, self.face+POSITION_BIN/2],
                       [self.face], [math.nan, self.face+1]):
            with self.assertRaises(ValueError):
                assess(self.face-0.001, native_loaded_region=region,
                       nominal_positive_face=self.face)


if __name__ == '__main__':
    unittest.main()
