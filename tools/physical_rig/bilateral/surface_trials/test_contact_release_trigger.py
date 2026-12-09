import math
import unittest
from dataclasses import replace

from contact_release_trigger import MovingUnloadTrigger,Observation,POSITION_BIN


class TriggerTest(unittest.TestCase):
    def feed(self,detector,start=8.,reverse=False,inactive=False,arriving_late=False):
        output=None;sign=detector.sign*(-1 if reverse else 1)
        for j in range(12):
            time=start+j*.002
            for axis in (1,2,3):
                q=(detector.boundary if axis==2 else 0.)
                q+=(sign if axis in (1,2)else -sign)*(3*POSITION_BIN+j*POSITION_BIN/3)
                o=Observation(axis,100+j,time,time+(.025 if arriving_late else .0001*axis),q,True,not inactive)
                output=detector.observe(o)
        return output

    def near(self,d):
        d.observe(Observation(2,1,0.,0.,d.boundary,True,True))

    def test_first_latch_both_faces(self):
        for face in ('upper','lower'):
            d=MovingUnloadTrigger(0.,face);self.near(d);event=self.feed(d)
            self.assertIsNotNone(event);self.assertGreaterEqual(event['relative_time'],8.)
            first=event['host_time'];self.assertLess(first,8.022)
            # Later still-valid observations cannot move the selected event.
            o=Observation(1,200,9.,9.,0.,True,True)
            self.assertIs(d.observe(o),event);self.assertEqual(event['host_time'],first)

    def test_no_prior_surface(self):
        self.assertIsNone(self.feed(MovingUnloadTrigger(0.,'lower')))

    def test_window_and_direction(self):
        for options in ({'start':7.},{'start':25.9},{'reverse':True},{'inactive':True},{'arriving_late':True}):
            d=MovingUnloadTrigger(0.,'lower');self.near(d);self.assertIsNone(self.feed(d,**options))
        self.assertTrue(d.now is not None)

    def test_static_axis_prevents_trigger(self):
        d=MovingUnloadTrigger(0.,'lower');self.near(d)
        for j in range(15):
            for axis in (1,2,3):
                time=8+j*.002;pos=d.boundary+4*POSITION_BIN if axis==2 else ((1 if axis==1 else -1)*j*POSITION_BIN)
                self.assertIsNone(d.observe(Observation(axis,100+j,time,time+.0001*axis,pos,True,True)))

    def test_bad_observations_do_not_mutate(self):
        d=MovingUnloadTrigger(0.,'lower');o=Observation(1,1,1.,1.,0.,True,True);d.observe(o)
        before=(d.now,dict(d.last),{a:tuple(h)for a,h in d.histories.items()},d.near_face,d.event)
        for bad in (o,replace(o,axis=0,sequence=2),replace(o,sequence=0),replace(o,sequence=2,receive_time=2.),replace(o,sequence=2,arrival_time=.9),replace(o,sequence=2,position=math.nan),replace(o,sequence=2,absolute_valid=1)):
            with self.assertRaises(ValueError):d.observe(bad)
            self.assertEqual(before,(d.now,dict(d.last),{a:tuple(h)for a,h in d.histories.items()},d.near_face,d.event))

    def test_gap_rebuilds_history(self):
        d=MovingUnloadTrigger(0.,'lower');self.near(d)
        d.observe(Observation(1,1,8.,8.,0.,True,True))
        d.observe(Observation(1,3,8.002,8.002,.01,True,True))
        self.assertEqual(len(d.histories[1]),1);self.assertIsNone(d.event)


if __name__=='__main__':unittest.main()
