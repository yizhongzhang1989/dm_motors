import copy
import unittest
from onset_stop_recovery_audit import review_recovery


def example():
    requests=[];replies=[]
    for batch,at in enumerate([1_000_000_000,1_051_000_000]):
        for axis in (1,2,3):
            q=dict(axis=axis,id=batch*3+axis,operation=2,at=at+axis)
            requests.append(q)
            replies.append(dict(axis=axis,at=at+1_000_000+axis,
                                value=dict(client_id='session287-ac-onset-source',request_id=q['id'],success=True)))
    result=dict(fd={'1':1_052_000_001,'3':1_052_000_003},tail_witness={'present':True},problem='injected pause')
    rec=dict(requests=requests,replies=replies,
             marks=[dict(label='STOP-RETRY',at=1_051_000_000,round=1,requests=requests[3:])],
             stop_recovery=dict(started=1_001_000_000,deadline=2_001_000_000,
                                period_ns=50_000_000,maximum_retries=19,retries=1,
                                done_at=1_053_000_000,last_poll=1_053_000_000))
    capture=dict(control_replies=copy.deepcopy(replies),completed=[
        dict(value=dict(frame=dict(received_steady=t,can_id=int(axis),data=[255]*7+[253])))
        for axis,t in result['fd'].items()])
    return rec,result,capture


class RecoveryAuditTests(unittest.TestCase):
    def test_exact_recorded_recovery(self):
        rec,result,capture=example()
        checked=review_recovery(rec,result,capture,'source')
        self.assertEqual(checked['retries'],1)
        self.assertEqual(checked['confirmation_ms'],52.)
        self.assertEqual(checked['recovery_FD']['1']['request_id'],4)

    def test_timing_identity_and_missing_evidence(self):
        mutations=[
            lambda r,s,c:r['stop_recovery'].update(deadline=9_000_000_000),
            lambda r,s,c:r['stop_recovery'].update(retries=2),
            lambda r,s,c:r['marks'][0].update(at=1_050_999_999),
            lambda r,s,c:r['stop_recovery'].update(done_at=None),
            lambda r,s,c:s['fd'].update({'1':1_052_000_002}),
            lambda r,s,c:c['completed'][0]['value']['frame'].update(data=[255]*8),
            lambda r,s,c:r['replies'].pop(0),
            lambda r,s,c:c['control_replies'][0]['value'].update(success=False),
            lambda r,s,c:r.update(stop_recovery=None,marks=[]),
            lambda r,s,c:r['requests'][-1].update(operation=1),
        ]
        for mutate in mutations:
            with self.subTest(mutation=mutate):
                rec,result,capture=example();mutate(rec,result,capture)
                with self.assertRaises((AssertionError,TypeError)):
                    review_recovery(rec,result,capture,'source')


if __name__ == '__main__':
    unittest.main()
