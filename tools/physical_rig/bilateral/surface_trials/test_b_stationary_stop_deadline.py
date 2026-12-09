import math
import unittest
from b_stationary_stop_deadline import StopDeadline


class StopDeadlineTests(unittest.TestCase):
    def prepared(self):
        p=StopDeadline(10.)
        for a in p.axes:p.submitted(a,'monitor',100+a,10.001)
        return p

    def finish(self,p):
        for a in p.axes:
            p.wire_fd(a,10.002,10.003)
            p.reply(a,'monitor',100+a,True,10.002,10.004)

    def test_complete_is_not_disabled_proof(self):
        p=self.prepared();self.finish(p)
        self.assertTrue(p.tick(10.006))
        self.assertFalse(p.report()['disabled_hardware_proved'])
        self.assertTrue(p.report()['off_tail_proof_required'])

    def test_raw_fd_can_arrive_before_request_callback(self):
        p=StopDeadline(10.)
        for a in p.axes:p.wire_fd(a,10.002,10.003)
        for a in p.axes:
            p.submitted(a,'monitor',100+a,10.001)
            p.reply(a,'monitor',100+a,True,10.002,10.004)
        self.assertTrue(p.tick(10.006))

    def test_reply_only_never_passes(self):
        p=self.prepared()
        for a in p.axes:p.reply(a,'monitor',100+a,True,10.002,10.003)
        self.assertFalse(p.tick(10.021));self.assertIn('raw FD',p.failure)

    def test_fd_only_never_passes(self):
        p=self.prepared()
        for a in p.axes:p.wire_fd(a,10.002,10.003)
        self.assertFalse(p.tick(10.051));self.assertIn('reply',p.failure)

    def test_late_publication(self):
        p=StopDeadline(10.);p.submitted(2,'monitor',102,10.005)
        self.assertIsNotNone(p.failure)

    def test_late_fd_and_late_receipt(self):
        for stamp,observed in ((10.021,10.022),(10.019,10.021)):
            p=self.prepared();p.wire_fd(2,stamp,observed)
            self.assertIsNotNone(p.failure)

    def test_failure_is_latched(self):
        p=self.prepared();self.assertFalse(p.tick(10.021));first=p.failure
        self.finish(p);self.assertFalse(p.tick(10.025));self.assertEqual(p.failure,first)

    def test_wrong_reply_or_duplicate(self):
        for source,request,success,stamp,observed in (
                ('other',102,True,10.002,10.003),('monitor',999,True,10.002,10.003),
                ('monitor',102,False,10.002,10.003),('monitor',102,True,10.,10.003),
                ('monitor',102,True,10.002,10.023)):
            p=self.prepared();p.reply(2,source,request,success,stamp,observed)
            self.assertIsNotNone(p.failure)
        p=self.prepared();self.finish(p);p.reply(2,'monitor',102,True,10.002,10.004)
        self.assertIsNotNone(p.failure)

    def test_missing_peer(self):
        p=self.prepared()
        for a in (2,1):
            p.wire_fd(a,10.002,10.003);p.reply(a,'monitor',100+a,True,10.002,10.004)
        self.assertFalse(p.tick(10.021));self.assertIsNotNone(p.failure)

    def test_invalid_values(self):
        for fence in (True,0.,-1.,math.nan,math.inf):
            with self.assertRaises(ValueError):StopDeadline(fence)
        for axis,stamp in ((True,10.002),(4,10.002),(2,math.nan),(2,9.999)):
            p=self.prepared();p.wire_fd(axis,stamp,10.003);self.assertIsNotNone(p.failure)

    def test_missing_submission(self):
        p=StopDeadline(10.);self.assertFalse(p.tick(10.005));self.assertIsNotNone(p.failure)

    def test_no_replacement_primary_request(self):
        p=self.prepared();p.submitted(2,'monitor',202,10.002);self.assertIsNotNone(p.failure)
        self.assertEqual(p.requests[2]['request_id'],102)


if __name__=='__main__':unittest.main()
