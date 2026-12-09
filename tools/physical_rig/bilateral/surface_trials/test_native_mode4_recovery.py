import unittest
from native_mode4_move import Observation
from native_mode4_move_proof import MoveProof


class RecoveryGateTest(unittest.TestCase):
    def ready(self):
        o=Observation.__new__(Observation);o.p=MoveProof();o.p.fail('recorded velocity violation')
        o.p.latest={a:dict(ns=1_000_000_000,status=0,velocity=.012)for a in(1,2,3)}
        o.states={a:dict(at=1.,value=dict(phase=0,status=0,ready=True,feedback_fresh=True,
            absolute_position_valid=True,feedback_receive_time=1.,host_fault=False,device_fault=False,
            target_active=False,task_active=False,active_source=''))for a in(1,2,3)}
        o.status=dict(at=1.,value=dict(all_quiet=True,maintenance_owner=''))
        o.legacy=dict(at=1.,value=dict(phase=0,stop_confirmed=True))
        return o

    def test_fresh_disabled_requires_broker_quiet(self):
        o=self.ready();self.assertTrue(o.recovery_ready(1.001))
        o.status['value']['all_quiet']=False
        self.assertFalse(o.recovery_ready(1.001))
        o.status['value'].update(all_quiet=True,maintenance_owner='old_operation')
        self.assertFalse(o.recovery_ready(1.001))

    def test_fault_or_active_or_stale_state_cannot_admit_restoration(self):
        for key,value in [('host_fault',True),('device_fault',True),('target_active',True),
                          ('task_active',True),('active_source','still_active'),('status',1),('phase',3),
                          ('feedback_receive_time',.97),('absolute_position_valid',False)]:
            o=self.ready();o.states[3]['value'][key]=value
            with self.subTest(key=key):self.assertFalse(o.recovery_ready(1.001))

    def test_remaining_physical_motion_or_stale_broker_is_rejected(self):
        o=self.ready();o.p.latest[1]['velocity']=.10989
        self.assertFalse(o.recovery_ready(1.001))
        o=self.ready();o.status['at']=.8
        self.assertFalse(o.recovery_ready(1.001))
        o=self.ready();o.legacy['value']['stop_confirmed']=False
        self.assertFalse(o.recovery_ready(1.001))

    def test_gate_never_erases_the_original_failure(self):
        o=self.ready();self.assertTrue(o.recovery_ready(1.001))
        self.assertEqual(o.p.failure,'recorded velocity violation')
        o.p.failure=None;self.assertFalse(o.recovery_ready(1.001))


if __name__=='__main__':unittest.main()
