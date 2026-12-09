import unittest
from ac_slow_coast_tail_audit import physical_samples, observer_off


class CoastTailAuditTests(unittest.TestCase):
    def row(self, t, **kwargs):
        return dict(receive_time=t, velocity=kwargs.get('velocity', .02),
                    position=kwargs.get('position', 1.), native_position=1., torque=kwargs.get('torque', .1))

    def check(self, rows, commands=None):
        return physical_samples(rows, commands if commands is not None else [(1.,(1.,0.,20.,.2,0.))],
                                1.,1.,1.005,1.,3.01)

    def test_two_second_tail_is_not_truncated_at_abort(self):
        for field,value in [('velocity',.50001),('position',1.20001),('torque',.80001)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.check([self.row(1.002),self.row(3.005,**{field:value})])

    def test_full_effort_between_abort_and_off(self):
        with self.assertRaisesRegex(ValueError,'P\\+D\\+FF'):
            self.check([self.row(1.004)], [(1.,(1.05,0.,20.,0.,0.))])

    def test_effort_ends_only_at_proved_off(self):
        result=self.check([self.row(1.002),self.row(1.005),self.row(3.005)])
        self.assertEqual(result['samples'],3)
        self.assertEqual(result['full_effort_samples'],1)

    def test_future_or_stale_raw_cannot_explain_enabled_sample(self):
        for stamp in (.97,1.005):
            with self.subTest(stamp=stamp),self.assertRaises(ValueError):
                self.check([self.row(1.004)],[(stamp,(1.,0.,20.,.2,0.))])

    def test_staggered_observers_bind_their_own_first_acquisition(self):
        samples=[dict(receive_time=t,feedback_count=count,target_active=False)
                 for t,count in [(1.002,101),(1.004,102),(1.006,103)]]
        compact={(1,round(r['receive_time']*1e9)):0 for r in samples}
        fds=[1.001,1.003]
        parent=dict(fence=1.,fd=1.001,count=100,matched=samples[0])
        monitor=dict(fence=1.0025,fd=1.003,count=101,matched=samples[1])
        self.assertEqual(observer_off(1,parent,samples,compact,fds),1.002)
        self.assertEqual(observer_off(1,monitor,samples,compact,fds),1.004)
        for invalid in [dict(monitor,matched=samples[0]),dict(monitor,matched=samples[2]),
                        dict(monitor,fd=1.001)]:
            with self.assertRaises(ValueError): observer_off(1,invalid,samples,compact,fds)
