import unittest
from ac_raw_capture import drain_closed_tail


def compact(axis,ns,status=0):
    return dict(can_id=0,data=[axis|(status<<4),128,0,127,247,255,22,22],
                received_steady=ns,length=8,fd=False,error=False,extended=False,rtr=False)


class Clock:
    def __init__(self):self.now=2.
    def __call__(self):return self.now
    def pause(self,seconds):self.now+=seconds


class Pipe:
    def __init__(self,batches):self.batches=list(batches);self.read_failure=None;self.p=self;self.count=0
    def poll(self):return None
    def drain(self,callback,**kwargs):
        self.count+=1
        for row in self.batches.pop(0) if self.batches else []:callback(row,0.)


class ClosedTailTests(unittest.TestCase):
    def check(self,rx,expected=None):
        clock=Clock();pipes=dict(rx=Pipe(rx),tx=Pipe([]))
        if expected:
            with self.assertRaises(expected):drain_closed_tail(pipes,2.,clock=clock,pause=clock.pause)
            return
        return drain_closed_tail(pipes,2.,clock=clock,pause=clock.pause),pipes

    def test_waits_for_each_axis_acquired_after_fixed_endpoint(self):
        result,pipes=self.check([[compact(a,1_999_000_000)for a in(1,2,3)],
            [compact(1,2_000_000_000),compact(2,2_001_000_000)],
            [compact(3,2_000_100_000)]])
        self.assertEqual(result['cutoff_ns'],2_000_000_000)
        self.assertEqual(pipes['rx'].count,3)
        self.assertEqual(pipes['tx'].count,3)
        self.assertFalse(result['skipped'])

    def test_stale_missing_axis_cannot_satisfy_endpoint(self):
        self.check([[compact(1,2_001_000_000),compact(2,2_001_000_000),compact(3,1_999_000_000)]],TimeoutError)

    def test_active_or_replayed_feedback_rejected(self):
        self.check([[compact(1,2_001_000_000,1)]],ValueError)
        self.check([[compact(1,1_999_000_000),compact(1,1_999_000_000)]],ValueError)

    def test_prior_reader_failure_is_not_reclassified(self):
        clock=Clock();pipes=dict(rx=Pipe([]),tx=Pipe([]));pipes['rx'].read_failure='lost sequence'
        result=drain_closed_tail(pipes,2.,clock=clock,pause=clock.pause)
        self.assertTrue(result['skipped']);self.assertEqual(pipes['rx'].count,0)
        self.assertEqual(pipes['rx'].read_failure,'lost sequence')


if __name__=='__main__':unittest.main()
