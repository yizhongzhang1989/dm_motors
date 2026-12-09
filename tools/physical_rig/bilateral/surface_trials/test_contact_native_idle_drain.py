import ast
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

from contact_native_idle_drain import transform

SOURCE=Path(sys.argv.pop(1)).read_text()
CHANGED=transform(SOURCE)

def function(source):
    fn=next(n for n in ast.parse(source).body if isinstance(n,ast.FunctionDef) and n.name=='native_priority_drain')
    def require(condition,message):
        if not condition:raise ValueError(message)
    env={'require':require};exec(compile(ast.Module(body=[fn],type_ignores=[]),'<actual-native-drain>','exec'),env)
    return env['native_priority_drain']


class NativeDrainTest(unittest.TestCase):
    def run_drain(self,source=CHANGED,available=0,previous=None,critical=False,fail_at=None):
        timing=dict(native_last_drain_enter=previous,native_skip_total=0,native_drain_total=0,
                    native={1:{'calls':0},3:{'calls':0}},native_deadline_probe=lambda now:critical)
        clock=[100.];polls=[0];checks=[0]
        def check():
            checks[0]+=1
            if checks[0]==fail_at:raise ValueError('original guard')
        def spin(**kwargs):
            self.assertEqual(kwargs,{'timeout_sec':0.});polls[0]+=1;clock[0]+=.00008
            if polls[0]<=available:timing['native'][1 if polls[0]%2 else 3]['calls']+=1
        error=None
        try:function(source)(NS(spin_once=spin),check,lambda:clock[0],timing)
        except ValueError as exc:error=str(exc)
        return timing,polls[0],checks[0],error

    def test_idle_ends_after_one_poll_instead_of_eight(self):
        old=self.run_drain(SOURCE);new=self.run_drain()
        self.assertEqual(old[1],8);self.assertEqual(new[1],1)
        self.assertEqual(new[0]['native_callbacks_after'],0)
        self.assertLess(new[0]['native_last_elapsed_s'],old[0]['native_last_elapsed_s'])

    def test_available_packets_are_drained_then_idle_detected(self):
        timing,polls,checks,error=self.run_drain(available=2)
        self.assertIsNone(error);self.assertEqual((polls,timing['native_callbacks_after']),(3,2))
        self.assertEqual(checks,7)

    def test_backlog_keeps_original_eight_ceiling(self):
        for source in (SOURCE,CHANGED):
            timing,polls,checks,error=self.run_drain(source,available=20)
            self.assertIsNone(error);self.assertEqual((polls,timing['native_callbacks_after']),(8,8))

    def test_failure_after_poll_is_not_hidden_by_idle_exit(self):
        timing,polls,checks,error=self.run_drain(fail_at=3)
        self.assertEqual(error,'original guard');self.assertEqual(polls,1)
        self.assertIsNotNone(timing['native_drain_exit'])

    def test_failure_before_poll_stops_without_a_poll(self):
        self.assertEqual(self.run_drain(fail_at=1)[1:],(0,1,'original guard'))

    def test_original_normal_and_critical_cadence_remain(self):
        self.assertEqual(self.run_drain(previous=99.998)[1],0)
        self.assertEqual(self.run_drain(previous=99.998,critical=True)[1],1)
        self.assertEqual(self.run_drain(previous=99.9995,critical=True)[1],0)

    def test_regressed_clock_still_rejected(self):
        self.assertIn('clock regressed',self.run_drain(previous=100.001)[3])

    def test_cannot_apply_twice(self):
        with self.assertRaises(ValueError):transform(CHANGED)


if __name__=='__main__':unittest.main()
