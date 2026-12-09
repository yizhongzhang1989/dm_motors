"""Bounded endpoint hold must retain independent expiry and motion limits."""
import struct,unittest
from native_mode4_release_proof import ReleaseProof
from native_mode4_move_proof import FC,FD
from test_native_mode4_move import feedback,task_request
import native_mode4_release_plan as plan


class EndpointDwellTest(unittest.TestCase):
    def ready(self):
        p=ReleaseProof();p.configure_integral_comparison();p.configure_endpoint_dwell()
        p.mode_writes=[dict(mode=4,ns=900000000)]
        p.integral_queries=[990000000];p.integral_replies=[dict(ns=991000000,raw=0)]
        for a in(1,2,3):p.frame('RX',0,feedback(a),10**9+a,1.001)
        p.arm(1.002,11.2296)
        p.frame('TX',771,struct.pack('<fHH',p.anchor,2,600),1003000000,1.003)
        p.frame('TX',771,FC,1004000000,1.004)
        p.accept_task(task_request(p),1.006,'test');p.task_seen_at=1.006
        p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),2119000000,2.119)
        for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3)),2120000000+a,2.12001)
        d=dict(start=2.125,endpoint=p.endpoint,source='test',token='lease')
        p.begin_release(d,2.121,'test');return p,d

    def message(self,p,d,seq):
        now=d['start']+(seq-1)*.01;ns=round(now*1e9)
        return dict(header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9)),client_id='test',token='lease',
            sequence=seq,request_id=0,valid_for=.03,hold_until_lease_expiry=False,
            target=dict(mode=4,position=d['endpoint'],velocity_limit=.02,
                current_ratio=plan.current_ratio(plan.sample((seq-1)*.01,p.endpoint_dwell)),
                velocity=0.,torque=0.,kp=0.,kd=0.))

    def handover(self,p,d):
        p.note_task_event(dict(state=3,task_id=10,client_id='test',
            result=dict(success=False,message='Superseded by a newer manual target')),d['start']+.0002)

    def test_plan_has_exact_100ms_prefix_and_original_withdrawal(self):
        codes=[plan.sample(i*.01,.1)for i in range(45)]
        self.assertEqual(codes[:10],[600]*10)
        self.assertEqual(codes[10:],[plan.sample(i*.01)for i in range(35)])
        self.assertIsNone(plan.sample(.45,.1))
        for dwell in(-.1,.05,.2,float('nan')):
            with self.subTest(dwell=dwell),self.assertRaises(ValueError):plan.sample(0.,dwell)

    def test_configuration_cannot_extend_other_profiles_or_active_epoch(self):
        with self.assertRaises(RuntimeError):ReleaseProof().configure_endpoint_dwell()
        p=ReleaseProof(3.2);p.integral_expected=0
        with self.assertRaises(RuntimeError):p.configure_endpoint_dwell()
        p,d=self.ready()
        with self.assertRaises(RuntimeError):p.configure_endpoint_dwell()
        self.assertEqual(p.summary()['endpoint_dwell'],.1)

    def test_complete_stream_holds_then_withdraws_with_unchanged_30ms_expiry(self):
        p,d=self.ready();p.watching=True
        for step in range(236):
            now=d['start']+step*.002
            if step%5==0 and step<225:
                seq=step//5+1;p.accept_setpoint(self.message(p,d,seq),now+.0001,round((now+.0001)*1e9))
                if seq==1:self.handover(p,d)
            code=plan.sample(min(step*.002,.449),.1)
            p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,code),round(now*1e9),now+.0002)
            for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3)),round(now*1e9)+a,now+.0003)
            p.tick(now+.0003)
        now=d['start']+.471;p.frame('TX',771,FD,round(now*1e9),now)
        for a in(1,2,3):p.frame('RX',0,feedback(a),round((now+.001)*1e9)+a,now+.0011)
        r=p.completed_release();self.assertEqual(r['last_sequence'],45);self.assertEqual(r['last_current'],1)
        self.assertAlmostEqual(p.fd*1e-9-r['last_source'],.031)

    def test_dwell_cannot_drop_current_change_endpoint_or_ignore_overspeed(self):
        p,d=self.ready()
        with self.assertRaisesRegex(RuntimeError,'fixed endpoint dwell'):
            p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,581),2175000000,2.175)
        p,d=self.ready()
        with self.assertRaisesRegex(RuntimeError,'position/velocity/current'):
            p.frame('TX',771,struct.pack('<fHH',p.endpoint+.001,2,600),2175000000,2.175)
        p,d=self.ready()
        with self.assertRaisesRegex(RuntimeError,'Measured velocity'):
            p.frame('RX',0,feedback(1,0,velocity=-.10989),2175000000,2.175)

    def test_source_loss_during_dwell_still_stops_in_30ms(self):
        p,d=self.ready()
        for seq in range(1,7):
            now=d['start']+(seq-1)*.01
            p.accept_setpoint(self.message(p,d,seq),now+.0001,round((now+.0001)*1e9))
            if seq==1:self.handover(p,d)
            p.frame('TX',771,struct.pack('<fHH',p.endpoint,2,600),round(now*1e9),now+.0002)
        now=d['start']+.081;p.frame('TX',771,FD,round(now*1e9),now)
        for a in(1,2,3):p.frame('RX',0,feedback(a),round((now+.001)*1e9)+a,now+.0011)
        p.completed_release(source_loss=True)
        with self.assertRaisesRegex(RuntimeError,'final nonzero'):p.completed_release()

    def test_total_activation_deadline_remains_1p75_seconds(self):
        p,d=self.ready()
        p.release['first_source']=d['start'];p.release['last_source']=2.64;p.release['handover']={}
        with self.assertRaisesRegex(RuntimeError,'Release FD deadline'):p.activation_deadlines(2.64)
        with self.assertRaisesRegex(RuntimeError,'total activation deadline'):p.activation_deadlines(2.753)


if __name__=='__main__':unittest.main(verbosity=2)
