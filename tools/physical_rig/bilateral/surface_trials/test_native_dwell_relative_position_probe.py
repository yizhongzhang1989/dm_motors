import copy
import test_native_relative_position_probe as shared
from native_dwell_relative_position_probe import DwellRelativePositionProbe
from native_mode4_move_proof import FD
class DwellTest(shared.RelativeTest):
    Probe=DwellRelativePositionProbe
    POSITIVE_SEQUENCE=8
    NEGATIVE_SEQUENCE=2
    PHASE_GROUPS=({2,3,4,5},{6,7},{8,9,10,11},{13})
    def test_fixed_dwell_pattern_and_short_profile_rejected(self):
        p=self.ready();self.assertEqual(p.OFFSETS,(0,-2,-2,-2,-2,0,0,2,2,2,2,0,0))
        self.assertEqual(p.COUNT,13);self.assertEqual((p.HOLD_SECONDS,p.STOP_DEADLINE),(.14,.16))
        self.assertTrue(p.summary()['dwell_relative_position_probe'])
        d=copy.deepcopy(p.stream_hold['definition']);d['offset_bins']=[0,-2,-2,0,2,2,0];p.stream_hold=None
        with self.assertRaises(RuntimeError):p.begin_stream_hold(d,1.006,'relative')
    def test_full_stop_route_enforces_new_window_without_changing_short_profile(self):
        for duration,allowed in ((.139,False),(.141,True),(.161,False)):
            p=self.ready();ns=p.fc+round(duration*1e9)
            if allowed:p.frame('TX',771,FD,ns,ns*1e-9)
            else:
                with self.assertRaises(RuntimeError):p.frame('TX',771,FD,ns,ns*1e-9)
        self.assertEqual(shared.RelativePositionProbe.HOLD_SECONDS,.08)
        self.assertEqual(shared.RelativePositionProbe.STOP_DEADLINE,.10)
    def test_complete_source_without_sufficient_active_wire_cannot_pass(self):
        p=self.ready()
        for seq in range(1,p.COUNT+1):self.source(p,seq);self.wire(p,seq)
        p.fd=p.fc+141_000_000;p.coff=p.fd+1_000_000;p.enable_count=1;p.seen_enabled=True
        with self.assertRaises(RuntimeError):p.completed_probe()

    def test_timer_path_honors_dwell_deadline_and_keeps_short_limit(self):
        p=self.ready()
        for seq in range(1,p.COUNT+1):self.source(p,seq);self.wire(p,seq)
        p.activation_deadlines(1.141)
        with self.assertRaisesRegex(RuntimeError,'Untasked activation deadline'):p.activation_deadlines(1.161)
        short=shared.RelativeTest().ready()
        with self.assertRaisesRegex(RuntimeError,'Untasked activation deadline'):short.activation_deadlines(1.101)
