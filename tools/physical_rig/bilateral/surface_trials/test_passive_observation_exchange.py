"""Order/causality regressions against the real passive contract; no ROS I/O."""
import copy
import itertools
import unittest

import passive_reference_contract as contract
from passive_observation_exchange import PassiveObservationExchange


def clocked(row, published, observed):
    row = copy.deepcopy(row)
    # A fixed ROS/steady offset; independently observed delivery times.
    row.update(source_stamp_ns=round((published + 1000) * 1e9),
               source_now_ns=round((observed + 1000) * 1e9))
    return row


def request(key=1):
    duration = getattr(contract, 'session_duration', lambda value: value)(2.)
    return dict(client_id='readA', kind=12, operation=1, duration=duration,
                valid_for=.05, addresses=[81], raw_values=[], write=False,
                token='', owner='', mode=0, data=False, value=0., task_id=0,
                operation_id=0, request_id=key)


def reply(key=1):
    return dict(client_id='readA', kind=12, request_id=key, success=True)


def sample(at=100.0015, count=1):
    ns = round(at * 1e9)
    return dict(valid=True, state=1, session_locked=False, device_sample_time_known=False,
                motor_id=1, source_id='readA', task_id=0, bus_epoch=123,
                register_address=81, sensor='output_encoder', output_position=0.,
                raw_value=0, requested_steady=ns, tx_steady=ns+100_000,
                rx_steady=ns+200_000, completed_steady=ns+300_000,
                observation_epoch=1, completed_count=count)


def fresh():
    gate = contract.PassiveReferenceContract({1:0., 2:0., 3:0.}, 'C', 'readA',
                                             ('stopP','stopM'), 123, (32767,33200), 99.)
    gate.arm(100.)
    return gate, PassiveObservationExchange(gate)


class ObservationExchangeTests(unittest.TestCase):
    def test_all_request_reply_sample_callback_orders(self):
        for order in itertools.permutations(('request','reply','observation')):
            with self.subTest(order=order):
                gate, join = fresh()
                for i, method in enumerate(order):
                    now = 100.003 + i*.001
                    row = (clocked(request(),100.001,now) if method=='request' else
                           clocked(reply(),100.0012,now) if method=='reply' else sample())
                    getattr(join,method)(row,now)
                    if method != 'request' and not join.requests:
                        self.assertEqual(gate.windows, [])
                join.tick(100.006)
                self.assertEqual(join.report()['joined'],1)
                self.assertEqual(join.report()['pending_samples'],0)
                self.assertEqual(gate.windows[0]['samples'],1)

    def test_missing_request_fails_at_existing_freshness_limit(self):
        gate, join = fresh(); join.reply(clocked(reply(),100.0012,100.002),100.002)
        self.assertEqual(gate.windows,[])
        join.tick(100.0211)
        with self.assertRaisesRegex(ValueError,'missing its actual request'):
            join.tick(100.021201)

    def test_missing_reply_and_late_reply_keep50ms_deadline(self):
        for late_reply in (False,True):
            gate, join = fresh(); join.request(clocked(request(),100.001,100.002),100.002)
            with self.assertRaises(ValueError):
                if late_reply:join.reply(clocked(reply(),100.0511,100.0512),100.0512)
                else:join.tick(100.0511)
            self.assertIsNone(gate.windows[0]['reply'])

    def test_failed_foreign_duplicate_or_prearm_reply_rejected(self):
        for change in ({'success':False},{'client_id':'foreign'},{'kind':2},{'request_id':True}):
            gate, join=fresh();row=reply();row.update(change)
            with self.assertRaises(ValueError):join.reply(clocked(row,100.0012,100.002),100.002)
            self.assertEqual(gate.windows,[])
        gate,join=fresh();gate.armed=None
        with self.assertRaisesRegex(ValueError,'before ARM'):join.reply(clocked(reply(),100.0012,100.002),100.002)
        gate,join=fresh();row=clocked(reply(),100.0012,100.002);join.reply(row,100.002)
        with self.assertRaisesRegex(ValueError,'Repeated'):join.reply(row,100.002)

    def test_source_chronology_not_callback_chronology(self):
        gate,join=fresh();join.reply(clocked(reply(),100.0009,100.002),100.002)
        with self.assertRaisesRegex(ValueError,'chronology'):
            join.request(clocked(request(),100.001,100.003),100.003)
        self.assertIsNone(gate.windows[0]['reply'])

    def test_stale_future_and_malformed_requests_do_not_complete_window(self):
        for observed,published in [(100.03,100.001),(100.001,100.002)]:
            gate,join=fresh()
            with self.assertRaises(ValueError):join.request(clocked(request(),published,observed),observed)
            self.assertEqual(gate.windows,[])
        gate,join=fresh();join.reply(clocked(reply(),100.0012,100.002),100.002)
        row=request();row['operation']=2
        with self.assertRaises(ValueError):join.request(clocked(row,100.001,100.003),100.003)
        self.assertEqual(gate.windows,[])

    def test_reply_wait_does_not_restart_the_freshness_clock(self):
        gate,join=fresh();join.reply(clocked(reply(),100.0012,100.002),100.002)
        with self.assertRaisesRegex(ValueError,'stale'):
            join.request(clocked(request(),100.002,100.022),100.022)
        self.assertEqual(join.report()['joined'],0)

    def test_missing_sample_request_or_stale_buffer_fails(self):
        gate,join=fresh();join.observation(sample(),100.003)
        self.assertEqual(gate.windows,[])
        with self.assertRaisesRegex(ValueError,'missing its actual request'):
            join.tick(100.0219)
        gate,join=fresh();row=sample();row['source_id']='foreign'
        with self.assertRaises(ValueError):join.observation(row,100.003)

    def test_queues_are_bounded_and_duplicate_sample_rejected(self):
        gate,join=fresh()
        for key in range(1,5):join.reply(clocked(reply(key),100.0012,100.002),100.002)
        with self.assertRaisesRegex(ValueError,'excess'):join.reply(clocked(reply(5),100.0012,100.002),100.002)
        gate,join=fresh();join.observation(sample(),100.003)
        with self.assertRaisesRegex(ValueError,'Repeated'):join.observation(sample(),100.003)
        gate,join=fresh()
        for i in range(8):join.observation(sample(100.0015+i*.0001,i+1),100.003)
        with self.assertRaisesRegex(ValueError,'capacity'):join.observation(sample(100.0024,9),100.003)

    def test_join_does_not_grant_enable_or_accept_bad_sample_bits(self):
        gate,join=fresh();join.reply(clocked(reply(),100.0012,100.002),100.002)
        with self.assertRaises(ValueError):gate.enable_fence(100.003)
        join.request(clocked(request(),100.001,100.003),100.003)
        with self.assertRaises(ValueError):gate.enable_fence(100.004)
        row=sample();row['output_position']=1.
        with self.assertRaisesRegex(ValueError,'raw register bits'):join.observation(row,100.004)
        self.assertEqual(gate.windows[0]['samples'],0)


if __name__ == '__main__':
    unittest.main()
