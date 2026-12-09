import copy
import unittest
from terminal_acceptance import BIN, normal_terminal, positioning_progress

class TerminalAcceptance(unittest.TestCase):
    def example(self):
        client='test_source'
        source=dict(success=True,reason='positioning_trip',source=client,actual_duration=19.,ended=20.,started=1.,max_gap=.003)
        withdrawal=dict(source=client,message_type='MotorRequest',operation=10,request_id=2**62,phase='neutral',monotonic_before=20.00001,monotonic_after=20.0001)
        def view(role,fence,control):
            return dict(role=role,problem=None,raw_violation=None,validation_failure=None,
                        controls=[dict(source=client,request=2**62,kind=2,operation=10,at=control)],
                        stop=dict(passed=True,observed_settled=True,duration=2.001,recorded_violation=None,fence=fence,reason='source_withdrawal_or_terminal'))
        owner=view('owner',20.0021,20.010)
        monitor=view('monitor',20.001,20.0008)
        owner.update(problem=repr(RuntimeError('State readiness/validity')),validation_failure=dict(scope='State readiness/validity',at=20.002,fields=['ready'],static_and_fault_checks_passed=True))
        return [owner,monitor,source,withdrawal,client]

    def test_bounded_peer_transition(self):
        x=self.example();self.assertTrue(normal_terminal(*x)['peer_transition'])
        x[0]['role']='monitor';x[1]['role']='owner'
        self.assertTrue(normal_terminal(x[1],x[0],*x[2:])['peer_transition'])

    def test_reject_nonterminal_or_wrong_evidence(self):
        changes=[(0,['validation_failure','fields'],['host_fault']),
                 (0,['validation_failure','static_and_fault_checks_passed'],False),
                 (0,['validation_failure','at'],20.0005),
                 (0,['controls',0,'at'],20.022),
                 (0,['controls',0,'source'],'unrelated'),
                 (0,['raw_violation'],'bad raw'),
                 (1,['problem'],'early fault'),
                 (1,['stop','fence'],19.99),
                 (1,['stop','observed_settled'],False),
                 (1,['stop','recorded_violation'],'tail failed'),
                 (2,['success'],False),(2,['reason'],'finite_duration'),
                 (2,['max_gap'],.021),(2,['ended'],20.003),
                 (3,['operation'],0),(3,['request_id'],123)]
        for index,path,value in changes:
            with self.subTest(path=path):
                x=self.example();target=x[index]
                for key in path[:-1]:target=target[key]
                target[path[-1]]=value
                self.assertFalse(normal_terminal(*x)['accepted'])

    def test_standard_and_early_stop(self):
        x=self.example();x[0]['problem']=None;x[0]['validation_failure']=None
        self.assertTrue(normal_terminal(*x)['accepted'])
        x[1]['stop']['fence']=19.9
        self.assertFalse(normal_terminal(*x)['accepted'])

    def test_trip_is_not_settled_endpoint(self):
        source=dict(success=True,reason='positioning_trip',started=1.,ended=2.)
        samples=[dict(p=-.1301,time=1.999,status=1),dict(p=-.1293,time=4.,status=0)]
        self.assertFalse(positioning_progress(0.,source,samples)['final_trip_threshold_reapplied'])
        for mutated in [[dict(p=-.129,time=1.999,status=1),samples[1]],
                        [dict(p=-.1301,time=1.95,status=1),samples[1]],
                        [dict(p=-.1301,time=2.001,status=1),samples[1]],
                        [dict(p=-.1301,time=1.999,status=0),samples[1]],
                        [samples[0],dict(p=-BIN,time=4.,status=0)],
                        [samples[0],dict(p=-.321,time=4.,status=0)]]:
            with self.assertRaises(ValueError):positioning_progress(0.,source,mutated)

if __name__=='__main__':unittest.main()
