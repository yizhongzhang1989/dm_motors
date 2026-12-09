import copy
import test_native_relative_position_probe as forward
from native_reverse_relative_position_probe import ReverseRelativePositionProbe
class ReverseTest(forward.RelativeTest):
    Probe=ReverseRelativePositionProbe
    POSITIVE_SEQUENCE=5
    NEGATIVE_SEQUENCE=2
    def test_reversed_order_is_fixed_and_forward_definition_rejected(self):
        p=self.ready();self.assertEqual(p.OFFSETS,(0,-2,-2,0,2,2,0))
        self.assertTrue(p.summary()['reverse_relative_position_probe'])
        d=copy.deepcopy(p.stream_hold['definition']);d['offset_bins']=[0,2,2,0,-2,-2,0];p.stream_hold=None
        with self.assertRaisesRegex(RuntimeError,'pattern changed'):p.begin_stream_hold(d,1.006,'relative')
