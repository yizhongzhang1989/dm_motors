import unittest,struct
from native_activation_hold_probe import ActivationHoldProbe
from native_mode4_move import Observation
class ActivationHoldTest(unittest.TestCase):
    def ready(self):
        p=ActivationHoldProbe('hold',speed_gain_raw=997444414);p.fc=1_000_000_000;p.fd=1_080_500_000;p.coff=1_082_000_000
        p.first_target=struct.pack('<fHH',11.2,2,600).hex();p.enable_count=1;p.seen_enabled=True;p.targets_after=40
        return p
    def test_complete_only_with_raw_hold_coverage(self):
        self.assertFalse(self.ready().completed_probe()['task_used'])
        for key,value in [('failure','fault'),('fd',None),('coff',None),('enable_count',2),('seen_enabled',False),('targets_after',19),('task_id',1),('task_at',1.01),('task_seen_at',1.02),('probe_terminal',{})]:
            p=self.ready();setattr(p,key,value)
            with self.assertRaises(RuntimeError):p.completed_probe()
    def test_tasks_and_events_forbidden(self):
        p=self.ready()
        with self.assertRaises(RuntimeError):p.accept_task({},1.,'hold')
        with self.assertRaises(RuntimeError):p.note_task_event({},1.)
    def test_unchanged100ms_stop_deadline(self):
        p=self.ready();p.fd=None;p.coff=None
        p.activation_deadlines(1.099)
        with self.assertRaises(RuntimeError):p.activation_deadlines(1.101)
    def test_pending_state_joins_raw_without_nonexistent_task(self):
        o=Observation.__new__(Observation);o.p=self.ready();o.p.fd=None;o.p.coff=None;o.record=lambda *a:None;o.pending_disabled_state=None
        d=dict(mode=4,phase=3,status=1,host_fault=False,device_fault=False,output_inhibited=False,target_active=False,task_active=False,active_source='',error='')
        self.assertTrue(o.check_state_flags(3,d,1.081));o.resolve_disabled_state(1.082);self.assertIsNotNone(o.pending_disabled_state)
        o.p.fd=1_080_500_000;o.resolve_disabled_state(1.083);self.assertIsNone(o.pending_disabled_state)
    def test_one_bin_task_start_jump_still_rejected(self):
        p=self.ready();p.anchor=11.2;q=struct.unpack('<fHH',bytes.fromhex(p.first_target))[0]
        p.target_limits(q,2,600,1_001_000_000,1.001)
        with self.assertRaises(RuntimeError):p.target_limits(q-.0003814697265625,2,600,1_003_000_000,1.003)
