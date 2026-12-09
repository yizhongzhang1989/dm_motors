import copy
import math
import unittest

import native_mode4_motion_release_plan as p


def history(speed=.03, phase=.23, end=1.35):
    result = {}
    for axis, direction in ((1,-1),(3,1)):
        rows=[]
        for i in range(101):
            t=end-.2+i*.002-.0005
            position=math.floor((phase*p.BIN+direction*speed*(t-end))/p.BIN)*p.BIN
            rows.append(dict(receive_time=t, position=position, feedback_count=100+i,
                             _raw='matched', _status=1, absolute_position_valid=True, target_active=True))
        result[axis]=rows
    return result


class CandidatePlanTest(unittest.TestCase):
    def test_finite_move_and_original_physical_limits(self):
        self.assertEqual(p.move_sample(0),(0.,0.))
        self.assertEqual(p.move_sample(.85),(.012,0.))
        self.assertEqual(p.move_sample(.8),(.012,0.))
        self.assertAlmostEqual(p.move_sample(.375)[1],.03)
        self.assertEqual((p.PHYSICAL_VELOCITY_LIMIT,p.PHYSICAL_TRAVEL_LIMIT,p.PHYSICAL_TORQUE_LIMIT),(.1,.015,.8))
        self.assertLessEqual(5.773503*p.MOVE_DISTANCE/p.MOVE_TIME**2,p.TASK_MAX_ACCELERATION)

    def test_source_progress_exceeds_existing_windows(self):
        for n in range(101):
            end=.35+n*.001
            for duration,needed,_ in p.WINDOWS:
                # Two nominal500Hz boundary omissions; no claim about a real motor.
                progress=p.move_sample(end-.002)[0]-p.move_sample(end-duration+.002)[0]
                self.assertGreater(progress,needed*p.BIN)

    def test_uniform_quantized_motion_has_both_windows(self):
        for phase in range(100):
            result=p.witness(history(phase=phase/100),1.35,1.)
            self.assertTrue(result['passed'])
            self.assertFalse(result['full_bilateral_qualified'])

    def test_old_slow_profile_cannot_supply_both_windows(self):
        for speed in (.003,.005,.00625,1.875*.005/1.1):
            for phase in range(100):
                self.assertFalse(p.witness(history(speed,phase/100),1.35,1.)['passed'])

    def test_stuck_axis_is_not_a_witness(self):
        for axis in (1,3):
            h=history()
            for r in h[axis]:r['position']=0.
            self.assertFalse(p.witness(h,1.35,1.)['passed'])

    def test_reversal_is_not_a_witness(self):
        self.assertFalse(p.witness(history(-.03),1.35,1.)['passed'])

    def test_insufficient_latest20ms_is_rejected(self):
        h=history()
        for rows in h.values():
            start=next(r['position'] for r in rows if r['receive_time']>=1.33)
            for r in rows:
                if r['receive_time']>=1.33:r['position']=start
        self.assertFalse(p.witness(h,1.35,1.)['passed'])

    def test_missing_raw_inactive_count_gap_or_stale_refused(self):
        for fault in ('raw','inactive','count','stale','missing_axis'):
            h=history()
            if fault=='raw':del h[1][-1]['_raw']
            if fault=='inactive':h[1][-1]['target_active']=False
            if fault=='count':h[1][-1]['feedback_count']+=1
            if fault=='stale':h[1]=h[1][:-4]
            if fault=='missing_axis':del h[3]
            with self.assertRaises(ValueError,msg=fault):p.witness(h,1.35,1.)

    def test_rapid_release_is_finite_nonzero_and_continues_position(self):
        values=p.release_samples(11.25,11.258,.028)
        self.assertEqual([v['current_code']for v in values],[600,1,1,1,1,1])
        self.assertEqual([v['sequence']for v in values],list(range(1,7)))
        self.assertTrue(all(v['velocity_code']==4 and v['valid_for']==.03 for v in values))
        self.assertGreater(values[-1]['position']-values[1]['position'],.0011)
        self.assertGreaterEqual(values[-1]['elapsed']+p.STREAM_TTL-values[1]['elapsed'],.05)

    def test_nonfinite_outside_move_and_handover_refused(self):
        for t in (-.001,.851,float('nan'),float('inf'),True):
            with self.assertRaises(ValueError):p.move_sample(t)
        for args in [(11.25,11.261,.03),(11.25,11.258,.005),(11.25,11.258,.04),
                     (11.25,float('nan'),.03),(float('inf'),11.25,.03), (1e12,1e12,.03)]:
            with self.assertRaises(ValueError):p.release_samples(*args)
        for end in (1.29,1.46,float('nan'),True):
            with self.assertRaises(ValueError):p.witness(history(),end,1.)

    def test_history_is_not_mutated(self):
        h=history();before=copy.deepcopy(h);p.witness(h,1.35,1.)
        self.assertEqual(h,before)


if __name__=='__main__':unittest.main()
