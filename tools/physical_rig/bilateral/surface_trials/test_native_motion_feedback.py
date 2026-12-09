import copy
import unittest

from native_motion_feedback import MotionFeedback,BIN


def sample(axis=1,count=1,ns=1_000_000_000,pc=40000,active=True):
    b=bytes([axis|(int(active)<<4),pc>>8,pc&255,127,247,255,25,25])
    q=-12.5+pc*BIN
    v=dict(motor_id=axis,feedback_count=count,receive_time=ns*1e-9,position=q+.0002,
           native_position=q,absolute_position=q+.0002,absolute_position_valid=True,position_wraps=0,
           velocity=-50+2047*100/4095,torque=-10+2047*20/4095,target_active=active)
    return b,v


class MotionFeedbackTest(unittest.TestCase):
    def test_both_callback_orders_preserve_native_counts(self):
        for reverse in (False,True):
            p=MotionFeedback()
            for i in range(20):
                ns=1_000_000_000+i*2_000_000;b,v=sample(count=101+i,ns=ns,pc=40000-i)
                calls=[lambda:p.observe_raw(1,ns,b,ns*1e-9+.0005),lambda:p.observe_feedback(1,v,ns*1e-9+.0005)]
                for call in calls[::-1]if reverse else calls:call()
            self.assertEqual([v['feedback_count']for v in p.snapshot()[1]],list(range(101,121)))

    def test_feedback_waits_for_raw_and_never_creates_raw(self):
        p=MotionFeedback();b,v=sample();p.observe_feedback(1,v,1.001)
        self.assertEqual(p.snapshot()[1],[])
        with self.assertRaisesRegex(ValueError,'matching raw'):p.tick(1.022)

    def test_raw_waits_without_creating_native_counter(self):
        p=MotionFeedback();b,v=sample();p.observe_raw(1,1_000_000_000,b,1.001)
        self.assertEqual(p.snapshot()[1],[]);self.assertIsNone(p.last_count[1])

    def test_raw_and_feedback_values_must_match(self):
        for field in ('native_position','velocity','torque'):
            p=MotionFeedback();b,v=sample();v[field]+=.001;p.observe_raw(1,1_000_000_000,b,1.001)
            with self.assertRaisesRegex(ValueError,'codec'):p.observe_feedback(1,v,1.001)

    def test_counter_gap_is_not_filled(self):
        p=MotionFeedback()
        for count,ns in ((1,1_000_000_000),(3,1_002_000_000)):
            b,v=sample(count=count,ns=ns);p.observe_raw(1,ns,b,ns*1e-9+.001)
            if count==3:
                with self.assertRaisesRegex(ValueError,'counter gap'):p.observe_feedback(1,v,ns*1e-9+.001)
            else:p.observe_feedback(1,v,ns*1e-9+.001)
        self.assertEqual(len(p.snapshot()[1]),1)

    def test_offset_change_is_not_rebased(self):
        p=MotionFeedback();b,v=sample();p.observe_raw(1,1_000_000_000,b,1.001);p.observe_feedback(1,v,1.001)
        b,v=sample(count=2,ns=1_002_000_000);v['position']+=.001;v['absolute_position']+=.001
        p.observe_raw(1,1_002_000_000,b,1.003)
        with self.assertRaisesRegex(ValueError,'offset changed'):p.observe_feedback(1,v,1.003)

    def test_disabled_metadata_is_preserved(self):
        p=MotionFeedback();b,v=sample(active=False);p.observe_raw(1,1_000_000_000,b,1.001);p.observe_feedback(1,v,1.001)
        self.assertFalse(p.snapshot()[1][0]['target_active']);self.assertEqual(p.snapshot()[1][0]['_status'],0)

    def test_pending_value_and_snapshot_are_copies(self):
        p=MotionFeedback();b,v=sample();before=copy.deepcopy(v);p.observe_feedback(1,v,1.001);v['position']=0.
        p.observe_raw(1,1_000_000_000,b,1.002);rows=p.snapshot();rows[1][0]['position']=0.
        self.assertEqual(p.snapshot()[1][0]['position'],before['position'])

    def test_window_snapshot_keeps_boundary_and_does_not_mutate_history(self):
        p=MotionFeedback()
        for i in range(3):
            ns=1_000_000_000+i*2_000_000;b,v=sample(count=i+1,ns=ns)
            p.observe_raw(1,ns,b,ns*1e-9+.001);p.observe_feedback(1,v,ns*1e-9+.001)
        rows=p.snapshot(1_002_000_000*1e-9)
        self.assertEqual([v['feedback_count']for v in rows[1]],[2,3])
        rows[1][0]['_raw'][0]=0
        self.assertEqual(len(p.snapshot()[1]),3)
        self.assertEqual(p.snapshot()[1][1]['_raw'][0],17)
        with self.assertRaises(ValueError):p.snapshot(float('nan'))

    def test_repeat_future_stale_invalid_identity_refused(self):
        p=MotionFeedback();b,v=sample()
        for now in (.99,1.03):
            with self.assertRaises(ValueError):p.observe_feedback(1,v,now)
        with self.assertRaises(ValueError):p.observe_feedback(3,v,1.001)
        p.observe_raw(1,1_000_000_000,b,1.001);p.observe_feedback(1,v,1.001)
        with self.assertRaisesRegex(ValueError,'repeated'):p.observe_feedback(1,v,1.002)


if __name__=='__main__':unittest.main()
