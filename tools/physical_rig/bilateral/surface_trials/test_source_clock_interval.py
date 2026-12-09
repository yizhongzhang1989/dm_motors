import unittest
from source_clock_interval import capture, publication_interval, overlaps


class SourceClockIntervalTest(unittest.TestCase):
    def row(self, lower_ns=100_000_001_000, width_ns=2000, age_ns=1_000_000):
        stamp = 1_700_000_000_000_000_000
        return dict(source_stamp_ns=stamp, source_now_ns=stamp+age_ns,
                    source_clock_before_ns=lower_ns+age_ns,
                    source_clock_after_ns=lower_ns+width_ns+age_ns)

    def test_delayed_conversion_does_not_reuse_callback_arrival(self):
        row = self.row()
        arrival = 100.00098
        self.assertLess(arrival-0.001, 100.)
        interval = publication_interval(row)
        self.assertAlmostEqual(interval['lower'], 100.000001)
        self.assertAlmostEqual(interval['upper'], 100.000003)
        self.assertTrue(overlaps(interval, 100., 100.0012))

    def test_capture_brackets_the_ros_read_in_order(self):
        calls = []
        def steady():
            calls.append('steady')
            return 100_001_000_000 if len(calls)==1 else 100_001_002_000
        def ros():
            calls.append('ros')
            return 1_700_000_000_001_000_000
        row = dict(source_stamp_ns=1_700_000_000_000_000_000)
        capture(row, ros, steady)
        self.assertEqual(calls, ['steady','ros','steady'])
        self.assertEqual(publication_interval(row)['uncertainty_ns'], 2000)

    def test_overlap_reports_uncertainty_at_endpoint(self):
        interval=publication_interval(self.row(99_999_999_000,2000))
        self.assertLess(interval['lower'],100.)
        self.assertGreater(interval['upper'],100.)
        self.assertTrue(overlaps(interval,100.,100.0012))

    def test_unambiguously_early_and_late_publication_rejected(self):
        self.assertFalse(overlaps(publication_interval(self.row(99_999_900_000)),100.,100.0012))
        self.assertFalse(overlaps(publication_interval(self.row(100_001_300_000)),100.,100.0012))

    def test_missing_pair_has_no_point_estimate_fallback(self):
        row=self.row();del row['source_clock_after_ns']
        with self.assertRaises(KeyError):publication_interval(row)

    def test_stale_future_and_invalid_fields_rejected(self):
        for age in (-1,20_000_000):
            with self.assertRaises(ValueError):publication_interval(self.row(age_ns=age))
        for key in self.row():
            for value in (True,0,-1,1.5):
                row=self.row();row[key]=value
                with self.assertRaises(ValueError):publication_interval(row)

    def test_clock_span_is_bounded(self):
        for width in (-1,50_001):
            with self.assertRaises(ValueError):publication_interval(self.row(width_ns=width))
        self.assertEqual(publication_interval(self.row(width_ns=50_000))['uncertainty_ns'],50_000)

    def test_invalid_event_window_rejected(self):
        for event,zero in ((101.,100.),(float('nan'),101.),(100.,float('inf'))):
            with self.assertRaises(ValueError):overlaps(publication_interval(self.row()),event,zero)


if __name__ == '__main__':
    unittest.main()
