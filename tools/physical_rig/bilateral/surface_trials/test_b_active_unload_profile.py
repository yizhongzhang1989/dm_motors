import math
import unittest
from b_active_unload_profile import knots, plan_rows, code_at, codes_between, release_complete
from b_first_motion_profile import plan_rows as original_rows

class ActiveUnloadProfileTest(unittest.TestCase):
    def test_exact_executed_loading_prefix(self):
        for mode, count in (('step',42),('ramp100ms',92)):
            rows=plan_rows(mode)
            self.assertEqual(len(rows),count)
            self.assertEqual(rows[:40],original_rows()[:40])
            self.assertEqual(rows[-1],original_rows()[-1])
            self.assertTrue(all(b['time']>a['time'] for a,b in zip(rows,rows[1:])))
            self.assertTrue(all(r['kp']==0 and r['kd']==819.5*5/4095 for r in rows))
    def test_step_holds_damping_and_balanced_code(self):
        self.assertEqual(code_at(.799999,'step'),2088)
        self.assertEqual(code_at(.800,'step'),2050)
        self.assertEqual(code_at(1.199999,'step'),2050)
        self.assertEqual(release_complete('step'),.800)
    def test_linear_release_and_tail(self):
        self.assertEqual(code_at(.800,'ramp100ms'),2088)
        self.assertEqual(code_at(.8500001,'ramp100ms'),2069)
        self.assertEqual(code_at(.9000001,'ramp100ms'),2050)
        self.assertEqual(code_at(1.199999,'ramp100ms'),2050)
        codes=[c for t,c in knots('ramp100ms') if .800<=t<1.2]
        self.assertTrue(all(a>=b for a,b in zip(codes,codes[1:])))
        self.assertEqual(release_complete('ramp100ms'),.900)
    def test_real_wire_quantization_and_force_cap(self):
        for mode in ('step','ramp100ms'):
            for r,(t,code) in zip(plan_rows(mode),knots(mode)):
                self.assertEqual(int((r['torque']+10)*4095/20),2047 if code is None else code)
                self.assertEqual(int(r['kd']*4095/5),819)
                self.assertLessEqual(r['torque'],.201)
        self.assertAlmostEqual((-10+2050*20/4095)+(-50+2047*100/4095),0.)
    def test_phase_interval_includes_release_edge(self):
        self.assertEqual(codes_between(.799,.801,'step'),{2088,2050})
        self.assertEqual(codes_between(.95,1.10,'ramp100ms'),{2050})
    def test_invalid_selection(self):
        for fn,args in ((knots,('unknown',)),(release_complete,('unknown',)),(code_at,(math.nan,'step')),(codes_between,(1.,0.,'step'))):
            with self.assertRaises(ValueError):fn(*args)
if __name__=='__main__':unittest.main()
