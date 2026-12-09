"""Request/reply source chronology, capabilities, and per-observer readiness."""
import copy
import unittest
from ac_independent_exchange import Capabilities,expected_configuration,source_clock,exchange
from test_ac_independent_proof import ready,clocked


def cap_messages(axis=1,request_stamp=2000000000,reply_stamp=2001000000):
    q=dict(client_id=str(axis),kind=4,request_id=123,valid_for=.3,
           source_stamp_ns=request_stamp,source_now_ns=2003000000)
    r=dict(client_id=str(axis),kind=4,request_id=123,success=True,ready=True,simulated=False,
           name='motor_'+str(axis),profile='j4310_v12',backend='serial',control_rate=500.,modes=[1],
           configuration=expected_configuration(axis),source_stamp_ns=reply_stamp,source_now_ns=2002000000)
    return q,r


class ExchangeTests(unittest.TestCase):
    def test_A_operation_callback_reordering(self):
        p=ready();p.phase('A_FD',32.25)
        r=clocked(dict(client_id='a',kind=2,request_id=101,success=True),32.252)
        q=dict(client_id='a',kind=2,operation=2,request_id=101,source_stamp_ns=32250100000,source_now_ns=32253000000)
        p.control_reply(r,32.252)
        self.assertFalse(p.operation_proved(2))
        p.control(q,32.253)
        self.assertTrue(p.operation_proved(2))

    def test_A_wrong_source_order_rejected(self):
        p=ready();p.phase('A_FD',32.25)
        p.control_reply(clocked(dict(client_id='a',kind=2,request_id=101,success=True),32.251),32.251)
        with self.assertRaisesRegex(ValueError,'chronology'):
            p.control(clocked(dict(client_id='a',kind=2,operation=2,request_id=101),32.252),32.252)

    def test_unmatched_reply_has_fixed_deadline(self):
        p=ready();p.phase('A_FD',32.25)
        p.control_reply(clocked(dict(client_id='a',kind=2,request_id=101,success=True),32.252),32.252)
        with self.assertRaisesRegex(ValueError,'matching request'):p._check_operations(32.273)

    def test_reply_after_50ms_rejected_immediately(self):
        p=ready();p.phase('A_FD',32.25)
        p.control(clocked(dict(client_id='a',kind=2,operation=2,request_id=101),32.251),32.251)
        with self.assertRaisesRegex(ValueError,'deadline'):
            p.control_reply(clocked(dict(client_id='a',kind=2,request_id=101,success=True),32.301),32.301)

    def test_capabilities_three_axes_and_reverse_callbacks(self):
        p=Capabilities({a:str(a)for a in (1,2,3)})
        for a in (1,2,3):
            q,r=cap_messages(a)
            p.reply(a,r,2.002)
            self.assertFalse(p.ready(2.003))
            p.request(a,q,2.003)
        self.assertTrue(p.ready(2.004))
        self.assertFalse(p.ready(3.504))
        self.assertEqual(p.pairs[1]['reply']['row']['configuration']['watchdog_timeout'],.2)
        self.assertEqual(p.pairs[3]['reply']['row']['configuration']['watchdog_timeout'],.1)

    def test_capability_invalid_envelopes(self):
        for field,value in [('request_id',124),('success',False),('ready',False),('simulated',True),
                            ('name','motor_2'),('backend','simulation'),('control_rate',250.),('source_stamp_ns',1999999999)]:
            with self.subTest(field=field):
                p=Capabilities({1:'1'});q,r=cap_messages();p.request(1,q,2.003);r[field]=value
                with self.assertRaises(ValueError):p.reply(1,r,2.004)
        p=Capabilities({1:'1'});q,r=cap_messages();p.request(1,q,2.003)
        r['configuration']['feedback_timeout']=.08
        with self.assertRaisesRegex(ValueError,'envelope'):p.reply(1,r,2.004)

    def test_capability_missing_request_stale_and_replay(self):
        p=Capabilities({1:'1'});q,r=cap_messages();p.reply(1,r,2.002)
        with self.assertRaisesRegex(ValueError,'matching request'):p.tick(2.023)
        p=Capabilities({1:'1'});p.request(1,q,2.003)
        with self.assertRaisesRegex(ValueError,'deadline'):p.tick(4.001)
        p=Capabilities({1:'1'});p.request(1,q,2.003)
        with self.assertRaisesRegex(ValueError,'Repeated'):p.request(1,q,2.004)
        p=Capabilities({1:'1'});q['source_now_ns']=2300000000
        with self.assertRaisesRegex(ValueError,'stale'):p.request(1,q,2.300)

    def test_delayed_readonly_reply_keeps_live_20ms_limit(self):
        p=Capabilities({1:'1'});q,r=cap_messages();p.request(1,q,2.003)
        r['source_now_ns']=2170000000
        p.reply(1,r,2.170)
        self.assertTrue(p.ready(2.171))
        with self.assertRaisesRegex(ValueError,'stale'):source_clock(r,2.170)
        q['kind']=r['kind']=2
        with self.assertRaisesRegex(ValueError,'Only read-only'):
            exchange(dict(row=q,observed=2.003),dict(row=r,observed=2.170),2.,2.3,.3)

    def test_readonly_reply_300ms_expired_or_future_is_rejected(self):
        for clock in (2301000000,2000999999):
            p=Capabilities({1:'1'});q,r=cap_messages();p.request(1,q,2.003)
            r['source_now_ns']=clock
            with self.assertRaisesRegex(ValueError,'stale'):p.reply(1,r,2.301)


if __name__=='__main__':unittest.main()
