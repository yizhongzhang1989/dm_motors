import copy,unittest
from fractions import Fraction
import native_a_damping_proof as a


class ADampingTest(unittest.TestCase):
    damping=1

    def setUp(self):
        profile=a.damping_profile(self.damping)
        self.target=profile['target'];self.wire=profile['wire'];self.codes=profile['codes']

    def ready(self):
        p=a.DampingProof('a',self.damping);p.feedback(999000000,0,1.);p.arm(1.)
        p.frame(a.ZERO,1001000000,1.0011);p.frame(a.FC,1002000000,1.0021)
        p.feedback(1003000000,1,1.0031);return p

    def message(self,seq=1,t=1.004):
        ns=round(t*1e9)
        return dict(client_id='a',token='',request_id=0,valid_for=.03,hold_until_lease_expiry=False,
            sequence=seq,header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9)),target=copy.deepcopy(self.target))

    def source(self,p,seq=1,t=1.004):
        p.source_message(self.message(seq,t),t+.0001,round((t+.0001)*1e9))

    def test_exact_wire_zero_bias_and_dissipative_command_law(self):
        self.assertEqual(a.decode(self.wire),self.codes)
        _,v,kp,kd,ff=a.decode(self.wire)
        vd=Fraction(v*100,4095)-50;d=Fraction(kd*5,4095);t=Fraction(ff*20,4095)-10
        self.assertEqual(kp,0);self.assertEqual(d,self.damping);self.assertEqual(d*vd+t,0)
        # Match the broker's decode order exactly, leaving no FF residual to repay.
        self.assertEqual(self.target['torque'],-10.+ff*20./4095.)
        self.assertEqual(int((self.target['torque']+10)/20*4095),ff)
        for velocity in (Fraction(-1,5),Fraction(-1,100),Fraction(0),Fraction(1,100),Fraction(1,5)):
            torque=d*(vd-velocity)+t
            self.assertEqual(torque,-self.damping*velocity);self.assertLessEqual(torque*velocity,0)

    def test_both_callback_orders_join_and_missing_source_fails(self):
        p=self.ready();p.frame(self.wire,1005000000,1.0051)
        self.assertFalse(p.prepared(1.006));self.source(p);self.assertTrue(p.prepared(1.006))
        p=self.ready();self.source(p);p.frame(self.wire,1005000000,1.0051)
        self.assertTrue(p.prepared(1.006))
        p=self.ready();p.frame(self.wire,1005000000,1.0051)
        with self.assertRaisesRegex(RuntimeError,'lacks observed live source'):p.tick(1.026)

    def test_wrong_source_ttl_token_sequence_and_native_tuple_are_rejected(self):
        for key,value in [('client_id','other'),('token','held'),('request_id',1),('valid_for',.05),
                          ('hold_until_lease_expiry',True),('sequence',2)]:
            p=self.ready();m=self.message();m[key]=value
            with self.subTest(key=key),self.assertRaises(RuntimeError):p.source_message(m,1.0041,1004100000)
        for key,value in [('kp',1.),('kd',.8),('velocity',.01),('torque',0.)]:
            p=self.ready();m=self.message();m['target'][key]=value
            with self.subTest(key=key),self.assertRaises(RuntimeError):p.source_message(m,1.0041,1004100000)
        p=self.ready();self.source(p)
        bad=bytearray(self.wire);bad[-1]+=1
        with self.assertRaisesRegex(RuntimeError,'tuple changed'):p.frame(bad,1005000000,1.0051)

    def test_mit_ttl_neutral_is_not_a_disabled_proof(self):
        p=self.ready();self.source(p);p.frame(self.wire,1005000000,1.0051)
        p.feedback(1020000000,1,1.0201)
        with self.assertRaisesRegex(RuntimeError,'explicit STOP'):p.tick(1.0241)
        with self.assertRaisesRegex(RuntimeError,'tuple changed'):p.frame(a.ZERO,1035000000,1.0351)
        self.assertIsNone(p.fd_ns);self.assertIsNone(p.off_ns)
        p.feedback(1035000000,1,1.0351)
        p.stop_fence(1.036);p.frame(a.FD,1037000000,1.0371);p.feedback(1038000000,0,1.0381)
        self.assertFalse(p.closed(1.039)['physical_passivity_proven'])

    def test_stop_requires_fresh_raw_off_and_cannot_resume(self):
        p=self.ready();self.source(p);p.frame(self.wire,1005000000,1.0051);p.stop_fence(1.01)
        p.frame(a.FD,1011000000,1.0111)
        with self.assertRaisesRegex(RuntimeError,'closure incomplete'):p.closed(1.012)
        p.feedback(1013000000,0,1.0131);p.closed(1.014)
        with self.assertRaisesRegex(RuntimeError,'after FD'):p.frame(self.wire,1015000000,1.0151)
        with self.assertRaisesRegex(RuntimeError,'re-enabled'):p.feedback(1016000000,1,1.0161)
        with self.assertRaisesRegex(RuntimeError,'feedback missing20ms'):p.closed(1.035)

    def test_live_source_cannot_hide_missing_feedback_or_dispatch(self):
        p=self.ready();self.source(p);p.frame(self.wire,1005000000,1.0051)
        self.source(p,2,1.014);self.source(p,3,1.024)
        with self.assertRaisesRegex(RuntimeError,'raw feedback missing20ms'):p.tick(1.0242)
        with self.assertRaisesRegex(RuntimeError,'gap exceeded20ms'):p.feedback(1024000000,1,1.0241)
        p=self.ready();self.source(p);p.frame(self.wire,1005000000,1.0051)
        self.source(p,2,1.014);p.feedback(1019000000,1,1.0191);self.source(p,3,1.024)
        with self.assertRaisesRegex(RuntimeError,'dispatch missing20ms'):p.tick(1.0251)

    def test_finite_deadline_and_stale_or_replayed_source_cannot_extend(self):
        p=self.ready();self.source(p);p.frame(self.wire,1005000000,1.0051)
        with self.assertRaises(RuntimeError):self.source(p)
        with self.assertRaisesRegex(RuntimeError,'stale/future'):p.source_message(self.message(2,1.014),1.05,1050000000)
        with self.assertRaisesRegex(RuntimeError,'schedule'):self.source(p,2,1.04)
        p.stop_fence(1.005)
        with self.assertRaisesRegex(RuntimeError,'after stop'):self.source(p,2,1.014)
        with self.assertRaisesRegex(RuntimeError,'deadline7s'):p.tick(8.001)


    def test_other_profile_cannot_replace_live_source_or_native_wire(self):
        other=a.damping_profile(3 if self.damping==1 else 1)
        p=self.ready();msg=self.message();msg['target']=other['target']
        with self.assertRaisesRegex(RuntimeError,'target changed'):p.source_message(msg,1.0041,1004100000)
        p=self.ready();self.source(p)
        with self.assertRaisesRegex(RuntimeError,'tuple changed'):p.frame(other['wire'],1005000000,1.0051)


class ADampingThreeTest(ADampingTest):
    damping=3


class ADampingProfileTest(unittest.TestCase):
    def test_unknown_nonfinite_and_boolean_profiles_are_rejected(self):
        for value in (True,False,None,'3',0,2,4,-1,float('nan'),float('inf')):
            with self.subTest(value=value),self.assertRaises(RuntimeError):a.DampingProof('a',value)
        self.assertEqual(a.damping_profile(1)['wire'],a.WIRE)
        self.assertEqual(a.damping_profile(3)['wire'].hex(),'7fff7ff000999807')


if __name__=='__main__':unittest.main(verbosity=2)
