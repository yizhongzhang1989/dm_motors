import unittest,struct,copy
from native_stream_hold_probe import StreamHoldProbe
class StreamHoldTest(unittest.TestCase):
    def ready(self):
        p=StreamHoldProbe('hold',speed_gain_raw=997444414);p.fc=1_000_000_000;p.anchor=11.2
        p.first_target=struct.pack('<fHH',11.2,2,600).hex();q=struct.unpack('<fHH',bytes.fromhex(p.first_target))[0]
        p.begin_stream_hold(dict(start=1.01,source='hold',token='lease',position=q),1.006,'hold');return p
    def msg(self,p,seq):
        t=1.01+(seq-1)*.01;return dict(client_id='hold',token='lease',request_id=0,sequence=seq,valid_for=.03,hold_until_lease_expiry=False,
          header=dict(stamp=dict(sec=1,nanosec=round((t-1)*1e9))),target=dict(mode=4,position=p.stream_hold['definition']['position'],velocity_limit=.02,current_ratio=.06,velocity=0,torque=0,kp=0,kd=0))
    def test_full_stream_and_raw_stop_coverage(self):
        p=self.ready()
        for seq in range(1,8):p.accept_setpoint(self.msg(p,seq),1.011+(seq-1)*.01,round((1.011+(seq-1)*.01)*1e9))
        p.fd=1_080_500_000;p.coff=1_082_000_000;p.enable_count=1;p.seen_enabled=True;p.targets_after=40
        self.assertEqual(p.completed_probe()['stream_count'],7)
    def test_foreign_held_stale_duplicate_and_gap_sources_rejected(self):
        for key,value in [('client_id','bad'),('token','bad'),('request_id',1),('sequence',2),('valid_for',.1),('hold_until_lease_expiry',True)]:
            p=self.ready();d=self.msg(p,1);d[key]=value
            with self.assertRaises(RuntimeError):p.accept_setpoint(d,1.011,1_011_000_000)
        p=self.ready()
        with self.assertRaises(RuntimeError):p.accept_setpoint(self.msg(p,1),1.05,1_050_000_000)
    def test_target_cannot_change(self):
        for key,value in [('position',11.201),('mode',1),('current_ratio',.061),('velocity_limit',.03),('velocity',.1),('torque',.001),('kp',1),('kd',1)]:
            p=self.ready();d=self.msg(p,1);d['target'][key]=value
            with self.assertRaises(RuntimeError):p.accept_setpoint(d,1.011,1_011_000_000)
    def test_observer_missing_source_stops_within20ms(self):
        p=self.ready();p.activation_deadlines(1.029)
        with self.assertRaisesRegex(RuntimeError,'absent20ms'):p.activation_deadlines(1.031)
        p=self.ready();p.accept_setpoint(self.msg(p,1),1.011,1_011_000_000)
        with self.assertRaisesRegex(RuntimeError,'missing20ms'):p.activation_deadlines(1.031)
    def test_plan_and_stream_cannot_repeat_or_continue_after_STOP(self):
        p=self.ready();d=p.stream_hold['definition']
        with self.assertRaises(RuntimeError):p.begin_stream_hold(d,1.006,'hold')
        p.fd=1_080_000_000
        with self.assertRaises(RuntimeError):p.accept_setpoint(self.msg(p,1),1.081,1_081_000_000)
    def test_plan_cannot_change_activation_reference_or_start_late(self):
        for key,value in [('source','bad'),('token',''),('position',11.201),('start',1.021)]:
            p=self.ready();d=copy.deepcopy(p.stream_hold['definition']);p.stream_hold=None;d[key]=value
            with self.assertRaises(RuntimeError):p.begin_stream_hold(d,1.006,'hold')
    def test_task_free_hold_without_stream_cannot_pass(self):
        p=self.ready();p.fd=1_080_500_000;p.coff=1_082_000_000;p.enable_count=1;p.seen_enabled=True;p.targets_after=40
        with self.assertRaises(RuntimeError):p.completed_probe()
