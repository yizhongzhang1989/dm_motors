import copy,unittest
from fractions import Fraction
import native_mit_force_plan as p
class ForcePlanTest(unittest.TestCase):
    def test_fixed_both_sign_ramps_holds_withdrawals_and_final_damping(self):
        self.assertEqual(p.COUNT,93)
        self.assertEqual(p.OFFSETS[:3],(0,0,0));self.assertEqual(p.OFFSETS[12:23],(-60,)*11)
        self.assertEqual(p.OFFSETS[23:28],(-48,-36,-24,-12,0))
        self.assertEqual(p.OFFSETS[57:68],(60,)*11)
        self.assertEqual(p.OFFSETS[68:73],(48,36,24,12,0));self.assertEqual(p.OFFSETS[73:],(0,)*20)
        self.assertLessEqual(max(abs(b-a)for a,b in zip(p.OFFSETS,p.OFFSETS[1:])),12)
    def test_exact_bias_cancellation_and_declared_D_plus_FF_not_FF_alone(self):
        for s in range(1,p.COUNT+1):
            for v in (Fraction(-1,10),Fraction(0),Fraction(1,10)):
                effort=p.exact_effort(s,v)
                self.assertEqual(effort,Fraction(p.offset(s)*20,4095)-5*v)
                self.assertLessEqual(abs(effort),Fraction(4,5))
                self.assertAlmostEqual(p.native_effort(s,float(v)),float(effort),places=13)
        self.assertGreater(p.summary()['full_native_effort_bound_Nm'],p.summary()['peak_nominal_force_Nm'])
        self.assertFalse(p.summary()['hardware_admission'])
    def test_all_targets_encode_to_declared_bytes_with_actual_floor_order(self):
        for s in range(1,p.COUNT+1):
            t=p.target(s)
            c=tuple(int((t[k]-lo)*n/(hi-lo))for k,lo,hi,n in
                    [('position',-12.5,12.5,65535),('velocity',-50,50,4095),('kp',0,500,4095),('kd',0,5,4095),('torque',-10,10,4095)])
            self.assertEqual(c,p.codes(s));self.assertEqual(p.decode(p.wire(s)),c)
            self.assertEqual(t['mode'],1);self.assertEqual(t['kp'],0);self.assertEqual(t['kd'],5)
    def test_exact_plan_rejects_sign_time_amplitude_and_identity_changes(self):
        d=p.definition(1.,'force');p.validate_definition(d,'force')
        for k,v in [('source','other'),('period',.02),('hold_seconds',1.),('stop_deadline',1.1),('offset_codes',[0]*93)]:
            x=copy.deepcopy(d);x[k]=v
            with self.assertRaises(RuntimeError):p.validate_definition(x,'force')
        for n in (0,94,True,1.0):
            with self.assertRaises(RuntimeError):p.target(n)
    def test_normal_stop_precedes_source_watchdog_and_ttl_for_bounded_start(self):
        # Planned stream begins5..10ms after raw FC. Last source must remain
        # alive until the normal STOP; all hard deadlines are separately checked.
        for start in (.005,.010):
            last=start+(p.COUNT-1)*p.PERIOD
            self.assertGreaterEqual(p.HOLD_SECONDS,last)
            self.assertLessEqual(p.HOLD_SECONDS-last,p.SOURCE_DEADLINE)
            self.assertLess(p.SOURCE_DEADLINE,p.TTL)
        self.assertLess(p.HOLD_SECONDS,p.STOP_DEADLINE)
    def test_every_transition_and_final_reference_requires_raw_evidence(self):
        self.assertIn(24,p.REQUIRED_EDGES);self.assertIn(69,p.REQUIRED_EDGES)
        self.assertEqual(p.REQUIRED_EDGES[-1],93)
        self.assertTrue(all(s in p.REQUIRED_EDGES for s in range(24,29)))
        self.assertTrue(all(s in p.REQUIRED_EDGES for s in range(69,74)))
