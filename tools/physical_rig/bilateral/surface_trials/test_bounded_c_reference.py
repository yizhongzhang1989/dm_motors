import itertools
import math
import random
import unittest
from decimal import Decimal, localcontext
import bounded_c_reference as k
from positive_full_cycle35_p164 import UPPER


def exact_corner_max(p, q, w, age):
    """Independent 32-corner oracle, without the expanded guard formula."""
    with localcontext() as context:
        context.prec = 60
        d = Decimal.from_float
        kp, kd = d(k.KP), d(k.KD)
        dp = Decimal(25)/65535+Decimal('.5')*d(age)
        dv, dkp, dkd, df = Decimal(100)/4095, Decimal(500)/4095, Decimal(5)/4095, Decimal(20)/4095
        return max(abs((kp+a*dkp)*(d(p)-d(q)-b*dp) +
                       (kd+c*dkd)*(-d(w)-e*dv)+f*df)
                   for a,b,c,e,f in itertools.product((-1,1), repeat=5))


class BoundedReferenceTest(unittest.TestCase):
    def inputs(self):
        p=k.center(round((8.+12.5)/k.POSITION_BIN-.5))
        origins={1:6.,2:UPPER-.25,3:p}
        return k.State(100.,p,round((p+12.5)/k.POSITION_BIN-.5),1,100.), dict(
            now=100.002,go=100.,direction=-1,c_sample_time=100.001,c_feedback_count=2,
            c_native_position=p,c_velocity=0.,positions=dict(origins),velocities={1:0.,2:0.,3:0.},
            sample_times={1:100.001,2:100.001,3:100.001},origins=origins,origin_c_native=p)

    def test_source_domain_original_boundaries(self):
        for q,w,age in [(0.,0.,.006),(0.,0.,-.001),(12.51,0.,0.),(0.,.5001,0.),(0.,math.nan,0.)]:
            with self.assertRaises(ValueError):k.source_interval(q,w,age)
        for w in (-.5,0.,.5):
            lo,hi=k.source_interval(0.,w,math.nextafter(.006,0.))
            self.assertLess(lo,hi)

    def test_affine_interval_and_independent_uncertainty_corners(self):
        rng=random.Random(1356)
        for _ in range(120):
            q=rng.uniform(-11.,11.);w=rng.uniform(-.5,.5);age=rng.uniform(0.,.005999)
            lo,hi=k.source_interval(q,w,age)
            for f in (.00001,.2,.5,.8,.99999):
                p=lo+(hi-lo)*f;bound=k.source_bound(p,q,w,age)
                self.assertLessEqual(bound,k.LIMIT)
                self.assertLessEqual(exact_corner_max(p,q,w,age),Decimal.from_float(bound))
            self.assertGreater(k.source_bound(lo-1e-7,q,w,age),k.LIMIT)
            self.assertGreater(k.source_bound(hi+1e-7,q,w,age),k.LIMIT)

    def test_stationary_trace_clamps_without_reference_windup(self):
        previous,args=self.inputs();origin=previous.reference;clamped=0
        for i in range(1,4001):
            now=100.+i*.002;sample=now-.001
            args.update(now=now,c_sample_time=sample,c_feedback_count=i+1,sample_times={a:sample for a in (1,2,3)})
            result=k.step(previous,**args)
            self.assertLessEqual(abs(result.state.reference-previous.reference),k.RATE*.002+1e-13)
            self.assertLessEqual(abs(result.state.code-previous.code),1)
            self.assertLessEqual(result.source_bound,.70)
            self.assertEqual(int(result.request['kp']*4095/500),82)
            self.assertEqual(int(result.request['kd']*4095/5),1638)
            self.assertFalse(result.hardware_admission)
            self.assertFalse(result.physical_motion_guaranteed)
            clamped+=result.clamped;previous=result.state
        self.assertGreater(clamped,1000)
        self.assertLess(origin-previous.reference,.07)
        self.assertEqual(previous.reference,k.center(previous.code))

    def test_hold_does_not_adjust_reference(self):
        previous,args=self.inputs();args['direction']=0
        result=k.step(previous,**args)
        self.assertEqual(result.state.reference,previous.reference)
        self.assertEqual(result.state.code,previous.code)

    def test_changed_admissible_set_stops_without_reference_jump(self):
        previous,args=self.inputs();args['positions'][3]+=.2;args['c_native_position']+=.2
        with self.assertRaisesRegex(ValueError,'previous reference'):k.step(previous,**args)

    def test_freshness_sequence_deadline_and_state_fail_closed(self):
        for change in [dict(now=100.),dict(now=126.),dict(now=100.02),dict(c_sample_time=99.99),
                       dict(c_sample_time=100.003),dict(c_feedback_count=0),dict(c_feedback_count=1),
                       dict(direction=True),dict(direction=2),dict(c_velocity=float('nan'))]:
            previous,args=self.inputs();args.update(change)
            with self.assertRaises(ValueError):k.step(previous,**args)
        previous,args=self.inputs();args['sample_times'][2]=99.99
        with self.assertRaises(ValueError):k.step(previous,**args)
        previous,args=self.inputs();args['positions'][2]=UPPER-.001;args['velocities'][2]=.201
        with self.assertRaises(ValueError):k.step(previous,**args)
        previous,args=self.inputs();previous=k.State(previous.time,previous.reference+.1,previous.code,1,100.)
        with self.assertRaises(ValueError):k.step(previous,**args)

    def test_current_geometry_only_tightens_original_projection(self):
        previous,args=self.inputs();nominal=k.nominal_interval(args['origin_c_native'],args['origins'])
        args['positions'][2]=UPPER-.001
        current=k.instantaneous_nominal_interval(args['c_native_position'],args['positions'],args['origins'])
        result=k.step(previous,**args)
        self.assertEqual(result.nominal_interval,nominal)
        self.assertGreater(current[0],nominal[0])
        self.assertGreaterEqual(result.request['position'],current[0])
        self.assertFalse(result.physical_motion_guaranteed)

    def test_original_projected_penetration_and_travel_reserves(self):
        previous,args=self.inputs();c=args['origin_c_native'];b=args['origins'][2]
        low,high=k.nominal_interval(c,args['origins'])
        self.assertLessEqual(b-(low-c)+k.POSITION_BIN,UPPER+.05+1e-13)
        self.assertLess(abs(low-c)+2*k.POSITION_BIN,.4)
        self.assertLess(abs(high-c)+2*k.POSITION_BIN,.4)
        result=k.step(previous,**args)
        self.assertGreaterEqual(result.source_bound,k.source_bound(result.request['position'],
            args['c_native_position'],args['c_velocity'],args['now']-args['c_sample_time']))

    def test_no_encoder_wrap_or_origin_reset(self):
        previous,args=self.inputs();args['origins'][2]+=2*math.pi
        with self.assertRaises(ValueError):k.step(previous,**args)
        for code in (-1,65535,True):
            with self.assertRaises(ValueError):k.center(code)
        previous,args=self.inputs();args['origin_c_native']=12.3
        with self.assertRaises(ValueError):k.step(previous,**args)


if __name__=='__main__':unittest.main()
