import unittest
import numpy as np
from rate_independent_output import PlayMemory,weighted_isotonic,fit_curve,predict_curve

class PlayTests(unittest.TestCase):
    def test_limits_reversal_and_memory(self):
        p=PlayMemory(1,0)
        self.assertEqual([p.update(q)for q in[0,1,2,3,2,1,0,-1,-2]], [0,0,1,2,2,2,1,0,-1])
    def test_zero_width_identity(self):
        p=PlayMemory(0,0)
        for x in [1,-4,2,.3]:self.assertEqual(p.update(x),x)
    def test_subdivision_preserves_rate_independent_endpoints(self):
        coarse=PlayMemory(.2,0);fine=PlayMemory(.2,0);last=0
        for q in [1,.7,-.2,.4,0]:
            target=coarse.update(q)
            for value in np.linspace(last,q,37)[1:]:fine.update(float(value))
            self.assertAlmostEqual(target,fine.output);last=q
    def test_extreme_initial_memories_converge_after_full_traversal(self):
        a=PlayMemory(.006,0,-.006);b=PlayMemory(.006,0,.006)
        for q in np.linspace(0,-.025,101):a.update(float(q));b.update(float(q))
        self.assertEqual(a.output,b.output)
    def test_reject_before_mutation(self):
        p=PlayMemory(.2,1);before=p.output
        for q in [float('nan'),float('inf')]:
            with self.assertRaises(ValueError):p.update(q)
            self.assertEqual(p.output,before)
        for args in [(-1,0),(.1,float('nan')),(.1,0,1)]:
            with self.assertRaises(ValueError):PlayMemory(*args)

class CurveTests(unittest.TestCase):
    def test_weighted_pool_adjacent_violators(self):
        np.testing.assert_allclose(weighted_isotonic([0,2,1,3],[1,1,1,1]),[0,1.5,1.5,3])
        np.testing.assert_allclose(weighted_isotonic([0,2,1,3],[1,3,1,1]),[0,1.75,1.75,3])
    def test_prediction_is_monotone_and_never_extrapolates(self):
        c=fit_curve([0,.001,.002,.003],[0,.003,.001,.004],[1,1,1,1],.001)
        pred,valid=predict_curve(c,np.linspace(-.001,.004,51))
        self.assertTrue(np.all(np.diff(pred[valid])>=0));self.assertTrue(np.all(np.isnan(pred[~valid])))
        self.assertEqual(c['training_range'],[0,.003])
    def test_training_weights_and_duplicates(self):
        c=fit_curve([0,0,1,1],[0,2,3,3],[3,1,1,1],.1)
        pred,valid=predict_curve(c,[0,1]);np.testing.assert_allclose(pred,[.5,3]);self.assertTrue(valid.all())
    def test_invalid_training_rejected(self):
        for values,weights in [([0,float('nan')],[1,1]),([0,1],[1,0])]:
            with self.assertRaises(ValueError):weighted_isotonic(values,weights)
        with self.assertRaises(ValueError):fit_curve([1,1],[0,1],[1,1])

if __name__=='__main__':unittest.main()
