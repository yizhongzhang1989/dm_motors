import copy
from types import SimpleNamespace
import unittest

from ab_recording_barrier import qualify_recording


def acknowledgement():
    return dict(type='ARM_RECORDING_QUALIFIED', request_sent=1., qualified_at=1.002,
                whole_recording_continuous=True,
                axes={str(a): dict(first_count=1, last_count=102, count=102,
                                  first_acquired=.8, last_acquired=1.002) for a in (1, 2, 3)})


class BarrierTests(unittest.TestCase):
    def run_barrier(self, replies, now=1.003):
        clock = [1.]
        sent = []
        child = SimpleNamespace(rows=[], send=sent.append)

        def wait(predicate, deadline):
            self.assertEqual(deadline, 1.2)
            self.assertFalse(predicate())
            child.rows.extend(replies)
            clock[0] = now
            predicate()

        result = qualify_recording(child, wait, lambda: clock[0])
        self.assertEqual(sent, ['QUALIFY 1.0\n'])
        return result, child

    def test_exact_fresh_acknowledgement_is_copied(self):
        result, child = self.run_barrier([acknowledgement()])
        child.rows[0]['axes']['1']['count'] = 1
        self.assertEqual(result['axes']['1']['count'], 102)

    def test_missing_rejected_duplicate_and_stale_acknowledgements(self):
        for replies, now in [([], 1.003),
                ([dict(type='ARM_RECORDING_REJECTED', reason='lost feedback')], 1.003),
                ([acknowledgement(), acknowledgement()], 1.003),
                ([acknowledgement()], 1.023), ([acknowledgement()], 1.201)]:
            with self.subTest(replies=replies, now=now), self.assertRaises(ValueError):
                self.run_barrier(replies, now)

    def test_identity_acquisition_and_count_mutations_fail(self):
        mutations = [lambda a: a.update(request_sent=.9),
                     lambda a: a.update(whole_recording_continuous=False),
                     lambda a: a['axes'].pop('2'),
                     lambda a: a['axes']['3'].update(count=101),
                     lambda a: a['axes']['1'].update(last_acquired=.999),
                     lambda a: a['axes']['1'].update(first_acquired=.99)]
        for mutation in mutations:
            ack = copy.deepcopy(acknowledgement())
            mutation(ack)
            with self.assertRaises(ValueError):
                self.run_barrier([ack])

    def test_preexisting_receipt_cannot_authorize_another_start(self):
        child = SimpleNamespace(rows=[acknowledgement()], send=lambda _: self.fail('No request allowed'))
        with self.assertRaises(ValueError):
            qualify_recording(child, lambda *_: self.fail('No wait allowed'), lambda: 1.)


if __name__ == '__main__':
    unittest.main()
