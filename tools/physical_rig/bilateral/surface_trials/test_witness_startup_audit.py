import copy
import unittest
from witness_startup_audit import audit_startup


def fixture():
    rows=[]; base=1_000_000_000
    for i in range(200):
        at=base+(i+1)*2_000_000; end=at-(43_000_000 if i==0 else 100_000)
        rows.append(dict(at=at,value=dict(epoch=42,dispatch_id=i+1,selected_steady=end-30,
            send_started_steady=end-20,send_completed_steady=end,context=dict(present=False),
            frame=dict(received_steady=end-10,can_id=2047,length=8,data=[1,0,204,0,0,0,0,0],
                       extended=False,rtr=False,error=False,fd=False,brs=False))))
    trace=[[r['at']+100,i+1,r['value']['send_completed_steady'],base] for i,r in enumerate(rows[:155])]
    begin=trace[29][0]; end=trace[-1][0]; ready=end+100
    result=dict(passed=True,count=200,typed_count=0,epoch=42,boot=base*1e-9,ready=ready*1e-9,
        status=[dict(at=base,value=dict(epoch=42,ready=True,error='',observer_dropped=0))],
        startup_stability=dict(boot_ns=base,required_stable_ns=250_000_000,freshness_ns=20_000_000,
            ready_deadline_ns=base+8_000_000_000,stable_since_ns=begin,ready_ns=end,last_poll_ns=end),
        startup_poll_proof=dict(columns=['at_ns','count','last_completed_ns','status_at_ns'],capacity=8192,rows=trace))
    return result,rows


class Tests(unittest.TestCase):
    def test_disabled_prefix_kept_and_independently_verified(self):
        r,rows=fixture();a=audit_startup(r,rows,2_000_000_000)
        self.assertEqual(a['all_records_retained'],200)
        self.assertEqual(a['max_prefix_age_ms'],43)
        self.assertEqual(a['verified_window_ns'],250_000_000)

    def test_bad_evidence_rejected(self):
        def context(r,x):x[0]['value']['context']['present']=True;r['typed_count']=1
        def enable(r,x):x[0]['value']['frame']['can_id']=1;x[0]['value']['frame']['data']=[255]*7+[252]
        def live_delay(r,x):x[170]['at']+=20_000_000
        def missing_poll(r,x):del r['startup_poll_proof']['rows'][50:70]
        def bad_count(r,x):r['startup_poll_proof']['rows'][100][1]-=1
        def bad_status(r,x):r['startup_poll_proof']['rows'][100][3]+=1
        def missing_trace(r,x):del r['startup_poll_proof']
        def short_window(r,x):r['startup_stability']['stable_since_ns']+=2_000_000
        def bad_clock(r,x):x[20]['value']['send_completed_steady']=x[20]['at']+1
        def bad_epoch(r,x):x[20]['value']['epoch']=43
        def dropped(r,x):r['status'][0]['value']['observer_dropped']=1
        for mutate in (context,enable,live_delay,missing_poll,bad_count,bad_status,missing_trace,short_window,bad_clock,bad_epoch,dropped):
            with self.subTest(case=mutate.__name__):
                r,x=fixture();mutate(r,x)
                with self.assertRaises((AssertionError,KeyError)):audit_startup(r,x)

    def test_parent_cannot_start_before_readiness(self):
        r,x=fixture()
        with self.assertRaises(AssertionError):audit_startup(r,x,1_100_000_000)


if __name__=='__main__':unittest.main()
