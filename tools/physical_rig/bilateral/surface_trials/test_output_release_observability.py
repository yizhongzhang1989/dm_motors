import unittest
import numpy as np
from output_release_observability import assess

class OutputObservationTest(unittest.TestCase):
    def setUp(self):
        self.t=np.arange(2501)/500
        self.proof=dict(evidence_verified=True,input_removed=True,bilateral_active=True,
                        master_unclamped=True,motion_verified=True)
    def run_case(self,a=None,b=None,**proof):
        z=np.zeros_like(self.t)
        return assess(self.t,{'A':z if a is None else a,'B':z if b is None else b},**dict(self.proof,**proof))
    def test_adjacent_B_levels_keep_strict_failure(self):
        b=np.where(np.arange(len(self.t))%4==0,.001556396484375,0.)
        r=self.run_case(b=b)
        self.assertEqual(r['status'],'passed')
        self.assertEqual(r['strict_original']['status'],'failed')
        self.assertFalse(r['physical_sub_milliradian_precision_qualified'])
        self.assertFalse(r['goal_complete'])
    def test_large_resolved_output_motion_not_hidden(self):
        for b in (.005*np.sin(2*np.pi*5*self.t),.003*self.t,np.where(self.t>4.7,.005,0.)):
            self.assertEqual(self.run_case(b=b)['status'],'failed')
    def test_A_original_criterion_preserved(self):
        self.assertEqual(self.run_case(a=.001*np.sin(2*np.pi*5*self.t))['status'],'failed')
    def test_relative_bound_adds_axis_observation_bounds(self):
        a=.00035*np.sin(2*np.pi*5*self.t);b=-.00155*np.sin(2*np.pi*5*self.t)
        r=self.run_case(a=a,b=b)
        self.assertTrue(r['recovery']['A']['passed'])
        self.assertTrue(r['recovery']['B']['passed'])
        self.assertLessEqual(r['recovery']['relative']['metrics']['terminal_range_rad'],.003963)
    def test_missing_evidence_never_passes(self):
        for name in self.proof:self.assertEqual(self.run_case(**{name:False})['status'],'ineligible')
    def test_raw_narrow_spike_is_not_resampled(self):
        b=np.zeros_like(self.t);b[2311]=.005
        self.assertEqual(self.run_case(b=b)['status'],'failed')
    def test_translation_and_sign(self):
        b=np.where(np.arange(len(self.t))%4==0,.001556396484375,0.)
        self.assertEqual(self.run_case(b=b)['status'],self.run_case(a=np.full_like(b,7.),b=-329.-b)['status'])
    def test_elastic_recovery_can_pass(self):
        b=.02*(1-np.exp(-self.t/.03))
        self.assertEqual(self.run_case(b=b)['status'],'passed')

if __name__=='__main__':unittest.main()
