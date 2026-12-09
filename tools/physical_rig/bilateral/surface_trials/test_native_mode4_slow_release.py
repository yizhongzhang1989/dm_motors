import struct
import unittest
from native_mode4_move_proof import MoveProof, FC, FD
from native_mode4_release_proof import ReleaseProof
from test_native_mode4_move import feedback, task_request
import test_native_mode4_release_proof as release_tests


class SlowReleaseTest(unittest.TestCase):
    def active(self):
        p=ReleaseProof(3.2)
        for a in(1,2,3):p.frame('RX',0,feedback(a),10**9+a,1.001)
        p.arm(1.002,11.2296)
        p.frame('TX',771,struct.pack('<fHH',p.anchor,2,600),1003000000,1.003)
        p.frame('TX',771,FC,1004000000,1.004)
        p.frame('TX',771,struct.pack('<fHH',p.anchor,2,600),1005000000,1.005)
        request=task_request(p);request['task']['duration']=3.2
        p.accept_task(request,1.006,'test');p.task_seen_at=1.006
        return p

    def ready(self):
        p=self.active()
        p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),4119000000,4.119)
        for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3)),4120000000+a,4.12001)
        d=dict(start=4.125,endpoint=p.endpoint,source='test',token='lease')
        p.begin_release(d,4.121,'test')
        return p,d

    def test_only_two_fixed_profiles_are_allowed(self):
        for duration in(0.,2.,float('nan'),float('inf'),100.):
            with self.subTest(duration=duration),self.assertRaises(RuntimeError):MoveProof(duration)
        self.assertEqual(MoveProof().duration,1.2)

    def test_wrong_duration_cannot_cross_profile(self):
        p=self.active();r=task_request(p)
        with self.assertRaisesRegex(RuntimeError,'trajectory contract'):p.accept_task(r,1.007,'test')

    def test_slow_profile_remains_finite_before_release(self):
        p=self.active();p.activation_deadlines(4.20)
        with self.assertRaisesRegex(RuntimeError,'completion FD'):p.activation_deadlines(4.307)

    def test_slow_profile_cannot_release_at_old_short_window(self):
        p=self.active();p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),2119000000,2.119)
        for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3)),2120000000+a,2.12001)
        with self.assertRaisesRegex(RuntimeError,'handover window'):
            p.begin_release(dict(start=2.125,endpoint=p.endpoint,source='test',token='lease'),2.121,'test')

    def test_source_deadlines_and_current_limits_do_not_expand(self):
        p,d=self.ready();helper=release_tests.ReleaseProofTest();p.accept_setpoint(helper.message(d,1),4.126,4126000000)
        p.note_task_event(helper.event(),4.127)
        with self.assertRaisesRegex(RuntimeError,'expiry FD'):p.activation_deadlines(4.176)
        with self.assertRaisesRegex(RuntimeError,'current boundary'):
            p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,601),4126000000,4.126)
        with self.assertRaisesRegex(RuntimeError,'Measured velocity'):
            p.frame('RX',0,feedback(status=1,velocity=.10989),4127000000,4.127)

    def test_full_slow_release_uses_same_nonzero_taper_and_stop(self):
        p,d=self.ready();helper=release_tests.ReleaseProofTest();p.watching=True
        import native_mode4_release_plan as plan
        for step in range(186):
            now=d['start']+step*.002
            if step%5==0 and step<175:
                seq=step//5+1;p.accept_setpoint(helper.message(d,seq),now+.0001,round((now+.0001)*1e9))
                if seq==1:p.note_task_event(helper.event(),now+.0002)
            p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,plan.sample(min(step*.002,.349))),round(now*1e9),now+.0002)
            for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3)),round(now*1e9)+a,now+.0003)
            p.tick(now+.0003)
        p.frame('TX',771,FD,4496000000,4.496)
        for a in(1,2,3):p.frame('RX',0,feedback(a),4497000000+a,4.4971)
        self.assertEqual(p.completed_release()['last_current'],1)
        self.assertEqual(p.enable_count,1)


if __name__=='__main__':unittest.main()
