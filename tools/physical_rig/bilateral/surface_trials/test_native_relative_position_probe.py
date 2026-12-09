import copy,struct,unittest
from native_relative_position_probe import RelativePositionProbe
from native_mode4_move_proof import POSITION_BIN
class RelativeTest(unittest.TestCase):
    Probe=RelativePositionProbe
    POSITIVE_SEQUENCE=2
    NEGATIVE_SEQUENCE=5
    PHASE_GROUPS=({2,3},{5,6},{7})
    def ready(self):
        p=self.Probe('relative',speed_gain_raw=997444414);p.fc=1_000_000_000;p.armed_at=.99;p.anchor=11.2
        p.first_target=struct.pack('<fHH',11.2,2,600).hex();q=struct.unpack('<fHH',bytes.fromhex(p.first_target))[0]
        p.begin_stream_hold(dict(start=1.01,source='relative',token='lease',position=q,offset_bins=list(p.OFFSETS)),1.006,'relative');return p
    def msg(self,p,seq):
        return dict(client_id='relative',token='lease',request_id=0,sequence=seq,valid_for=.03,hold_until_lease_expiry=False,
          header=dict(stamp=dict(sec=1,nanosec=10_000_000*seq)),target=dict(mode=4,position=p.position_for(seq),velocity_limit=.02,current_ratio=.06,velocity=0,torque=0,kp=0,kd=0))
    def source(self,p,seq):p.accept_setpoint(self.msg(p,seq),1.001+seq*.01,1_001_000_000+seq*10_000_000)
    def wire(self,p,seq,at=None,now=None):
        at=at or 1.002+seq*.01;p.frame('TX',771,struct.pack('<fHH',p.position_for(seq),2,600),round(at*1e9),now or at+.0001)
    def test_all_relative_phases_and_return_have_raw_proof(self):
        p=self.ready()
        for seq in range(1,p.COUNT+1):self.source(p,seq);self.wire(p,seq)
        self.assertTrue(p.relative_wire_complete());p.fd=p.fc+round((p.HOLD_SECONDS+.001)*1e9);p.coff=p.fd+1_000_000;p.enable_count=1;p.seen_enabled=True;p.targets_after=round(p.HOLD_SECONDS/.002)
        self.assertFalse(p.completed_probe()['physical_motion_proven'])
    def test_wire_can_arrive_before_source_callback_but_needs_join(self):
        p=self.ready();self.source(p,1);self.wire(p,2,now=1.021)
        self.assertEqual(len(p.relative_pending),1);self.source(p,2);self.assertFalse(p.relative_pending)
        p=self.ready();self.wire(p,2,now=1.021)
        with self.assertRaisesRegex(RuntimeError,'source20ms'):p.join_relative_wire(1.042)
    def test_unplanned_position_wrong_fields_and_early_step_rejected(self):
        for q,v,i,at in [(11.3,2,600,1.025),(11.2,4,600,1.025),(11.2,2,599,1.025)]:
            p=self.ready()
            with self.assertRaises(RuntimeError):p.target_limits(q,v,i,round(at*1e9),at)
        p=self.ready()
        with self.assertRaises(RuntimeError):self.wire(p,2,at=1.009)
    def test_old_position_cannot_persist_after_new_source_five_ms(self):
        p=self.ready();self.source(p,1);self.source(p,2)
        with self.assertRaisesRegex(RuntimeError,'old source'):self.wire(p,1,at=1.026)
    def test_missing_signed_phase_or_return_cannot_pass(self):
        for missing in self.PHASE_GROUPS:
            p=self.ready()
            for seq in range(1,p.COUNT+1):
                self.source(p,seq)
                if seq not in missing:self.wire(p,seq)
            self.assertFalse(p.relative_wire_complete())
    def test_source_pattern_is_fixed_and_includes_both_signs(self):
        p=self.ready();q=p.position_for(1);self.assertGreater(p.position_for(self.POSITIVE_SEQUENCE),q);self.assertLess(p.position_for(self.NEGATIVE_SEQUENCE),q);self.assertEqual(p.position_for(p.COUNT),q)
        for seq in range(1,p.COUNT+1):self.assertLessEqual(abs(p.position_for(seq)-q),2*POSITION_BIN+1e-6)
        d=copy.deepcopy(p.stream_hold['definition']);d['offset_bins']=[0]*p.COUNT;p.stream_hold=None
        with self.assertRaises(RuntimeError):p.begin_stream_hold(d,1.006,'relative')
    def test_constant_source_rejected_in_a_changed_phase(self):
        p=self.ready();self.source(p,1);d=self.msg(p,2);d['target']['position']=p.position_for(1)
        with self.assertRaises(RuntimeError):p.accept_setpoint(d,1.021,1_021_000_000)
    def test_negative_command_envelope_tracks_the_declared_native_reference(self):
        p=self.ready();p.anchor=p.position_for(1)+POSITION_BIN
        self.assertEqual(p.target_position_lower(),p.position_for(self.NEGATIVE_SEQUENCE))
        self.assertLess(p.target_position_lower(),p.anchor-2*POSITION_BIN)

    def test_full_frame_envelope_uses_encoded_reference_for_both_bounds(self):
        # AC052 rounded the positive target35nanorad above anchor+2bins.
        # Exercise the outer CAN route, not only target_limits(), including
        # activation references displaced either way by one feedback bin.
        for anchor in (11.245388938113337,11.240887641906738,11.2):
            for delta in (-POSITION_BIN,0,POSITION_BIN):
                p=self.ready();p.stream_hold=None;p.anchor=anchor
                p.first_target=struct.pack('<fHH',anchor+delta,2,600).hex()
                base=struct.unpack('<fHH',bytes.fromhex(p.first_target))[0]
                p.begin_stream_hold(dict(start=1.01,source='relative',token='lease',position=base,offset_bins=list(p.OFFSETS)),1.006,'relative')
                for seq in range(1,p.COUNT+1):self.source(p,seq);self.wire(p,seq)
                self.assertEqual(p.targets_after,p.COUNT)
                self.assertTrue(p.relative_wire_complete())
                self.assertEqual(p.target_position_lower(),p.position_for(self.NEGATIVE_SEQUENCE))
                self.assertEqual(p.target_position_upper(),p.position_for(self.POSITIVE_SEQUENCE))
    def test_adjacent_float_outside_each_encoded_limit_is_rejected(self):
        for seq,direction in ((self.POSITIVE_SEQUENCE,1),(self.NEGATIVE_SEQUENCE,-1)):
            p=self.ready()
            for n in range(1,seq+1):self.source(p,n)
            bits=struct.unpack('<I',struct.pack('<f',p.position_for(seq)))[0]
            outside=struct.unpack('<f',struct.pack('<I',bits+direction))[0]
            with self.assertRaisesRegex(RuntimeError,'outside fixed pattern'):
                p.frame('TX',771,struct.pack('<fHH',outside,2,600),round((1.002+seq*.01)*1e9),1.0021+seq*.01)
