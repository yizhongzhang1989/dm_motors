import copy,math,struct,unittest
from native_mode4_release_proof import ReleaseProof
from native_mode4_move_proof import FC,FD
from native_ac_damped_release_proof import JointProof
from test_native_mode4_move import feedback,task_request
import native_mode4_release_plan as plan


class MovingReleaseTest(unittest.TestCase):
    def ready(self,begin=True):
        p=ReleaseProof();p.configure_integral_comparison();p.configure_moving_release()
        for axis in(1,2,3):p.frame('RX',0,feedback(axis),10**9+axis,1.001)
        p.mode_writes=[dict(mode=4,ns=999000000)]
        p.integral_queries=[999100000];p.integral_replies=[dict(ns=999200000,raw=0)]
        p.arm(1.002,11.2296)
        p.frame('TX',771,struct.pack('<fHH',p.anchor,2,600),1003000000,1.0031)
        p.frame('TX',771,FC,1004000000,1.0041)
        p.accept_task(task_request(p),1.006,'test');p.task_seen_at=1.006
        p.frame('TX',771,struct.pack('<fHH',p.anchor+.00431,2,600),1801000000,1.8011)
        for axis in(1,2,3):p.frame('RX',0,feedback(axis,int(axis==3)),1802000000+axis,1.8021)
        definition=dict(start=1.806,endpoint=p.endpoint,source='test',token='lease',
                        reference_ns=p.last_target_ns,reference_position=p.last_target_q)
        if begin:p.begin_release(definition,1.8022,'test')
        return p,definition

    def message(self,p,seq):
        d=p.release['definition'];ns=round((d['start']+(seq-1)*.01)*1e9)
        return dict(header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9)),client_id='test',token='lease',
            sequence=seq,request_id=0,valid_for=.03,hold_until_lease_expiry=False,
            target=dict(mode=4,position=p.release_position(seq),velocity_limit=.02,
                current_ratio=plan.current_ratio(plan.sample((seq-1)*.01)),velocity=0.,torque=0.,kp=0.,kd=0.))

    def source(self,p,seq):
        t=p.release['definition']['start']+(seq-1)*.01
        p.accept_setpoint(self.message(p,seq),t+.0001,round((t+.0001)*1e9))

    def wire(self,p,seq,t):
        p.frame('TX',771,struct.pack('<fHH',p.release_position(seq),2,plan.sample((seq-1)*.01)),round(t*1e9),t+.0002)

    def handover(self,p):
        p.note_task_event(dict(state=3,result=dict(success=False,message='Superseded by a newer manual target')),1.8063)

    def test_only_short_zero_integral_original_bounds_and_D3_joint_are_allowed(self):
        with self.assertRaises(RuntimeError):ReleaseProof().configure_moving_release()
        with self.assertRaises(RuntimeError):JointProof('x',1,True)
        p=JointProof('x',3,True);self.assertTrue(p.moving_release)
        for action in (p.configure_moving_release,p.configure_velocity_comparison,p.configure_endpoint_dwell):
            with self.assertRaises(RuntimeError):action()
        p,d=self.ready();self.assertEqual(p.velocity_limits,{1:.1,2:.1,3:.1})

    def test_all35_positions_move_with_smooth_bounded_velocity_and_nonzero_current(self):
        p,d=self.ready();qs=[p.release_position(i)for i in range(1,36)]
        self.assertAlmostEqual(qs[-1]-qs[0],.00112,places=12)
        self.assertLessEqual(qs[0]-d['reference_position'],.000097)
        self.assertLessEqual(qs[-1],p.anchor+.006)
        vs=[(b-a)/.01 for a,b in zip(qs,qs[1:])]
        self.assertTrue(all(.003-1e-10<=v<=.005+1e-10 for v in vs))
        self.assertLessEqual(max(abs(b-a)/.01 for a,b in zip(vs,vs[1:])),.03001)
        encoded=[struct.unpack('<f',struct.pack('<f',q))[0]for q in qs]
        self.assertTrue(all(b>a for a,b in zip(encoded,encoded[1:])))
        self.assertTrue(all(plan.sample((i-1)*.01)==1 for i in range(31,36)))
        self.assertGreater(encoded[-1]-encoded[30],.00011)

    def test_full_ramp_joins_both_callback_orders_and_closes_after_TTL(self):
        p,d=self.ready();p.watching=True
        for step in range(186):
            now=d['start']+step*.002;seq=min(35,step//5+1)
            if step%5==0 and step<175 and seq%2:self.source(p,seq)
            self.wire(p,seq,now)
            if step%5==0 and step<175 and not seq%2:self.source(p,seq)
            if step==0:self.handover(p)
            for axis in(1,2,3):p.frame('RX',0,feedback(axis,int(axis==3)),round(now*1e9)+axis,now+.0003)
            p.tick(now+.0003)
        now=d['start']+.371;p.frame('TX',771,FD,round(now*1e9),now+.0001)
        for axis in(1,2,3):p.frame('RX',0,feedback(axis),round((now+.001)*1e9)+axis,now+.0011)
        r=p.completed_release();self.assertEqual(sorted(r['matched_sequences']),list(range(1,36)))
        self.assertFalse(r['pending_wire']);self.assertGreater(p.last_target_q,p.endpoint)

    def test_reference_must_be_observed_exact_fresh_and_within_envelope(self):
        for update in [dict(reference_ns=1800000000),dict(reference_position=11.234),dict(start=1.9),dict(endpoint=11.24)]:
            p,d=self.ready(False);d.update(update)
            with self.subTest(update=update),self.assertRaises(RuntimeError):p.begin_release(d,1.8022,'test')
        p,d=self.ready(False)
        with self.assertRaisesRegex(RuntimeError,'reference stale'):p.begin_release(d,1.807,'test')

    def test_planned_wire_without_observed_source_expires_and_cannot_complete(self):
        p,d=self.ready();self.wire(p,1,d['start']);self.handover(p)
        self.assertTrue(p.release['pending_wire'])
        with self.assertRaisesRegex(RuntimeError,'observed matching source20ms'):p.join_moving_wire(d['start']+.021)
        self.assertFalse(p.release['matched_sequences'])

    def test_fixed_position_or_changed_current_cannot_masquerade_as_moving(self):
        p,d=self.ready();msg=self.message(p,1);msg['target']['position']=d['endpoint']
        with self.assertRaises(RuntimeError):p.accept_setpoint(msg,1.8061,1806100000)
        p,d=self.ready();self.source(p,1);self.wire(p,1,d['start']);self.source(p,2)
        bad=struct.pack('<fHH',p.release_position(1),2,plan.sample(.01))
        with self.assertRaisesRegex(RuntimeError,'finite position/current plan'):p.frame('TX',771,bad,1816000000,1.8162)
        p,d=self.ready();self.source(p,1);self.wire(p,1,d['start'])
        bad=struct.pack('<fHH',p.endpoint+.002,2,600)
        with self.assertRaises(RuntimeError):p.frame('TX',771,bad,1808000000,1.8082)

    def test_moving_profile_retains_original_physical_bounds(self):
        for axis,fields in [(1,dict(velocity=-.10989)),(3,dict(status=1,torque=.81)),(3,dict(status=1,pc=62100))]:
            p,d=self.ready()
            with self.subTest(axis=axis,fields=fields),self.assertRaises(RuntimeError):
                p.frame('RX',0,feedback(axis,**fields),1805000000,1.8051)


if __name__=='__main__':unittest.main()
