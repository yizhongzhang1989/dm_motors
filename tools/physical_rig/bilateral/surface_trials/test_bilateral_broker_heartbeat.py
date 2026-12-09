import unittest

from bilateral_broker_heartbeat import PumpHeartbeat


class Message:
    def __init__(self, *, data):
        self.data = data


class Node:
    def __init__(self):
        self.messages = []
        self.fail = False

    def create_publisher(self, kind, topic, depth):
        self.topic, self.depth = topic, depth
        return self

    def publish(self, message):
        if self.fail:
            raise RuntimeError('publisher blocked/failed')
        self.messages.append(message.data)


class HeartbeatTests(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.node = Node()
        self.h = PumpHeartbeat(self.node, '/can/main', 11611085862134630030, 'owner',
                               clock=lambda: self.now, message_type=Message)

    def test_uint64_epoch_and_exact_cadence(self):
        self.assertTrue(self.h.pulse())
        self.now += 4_999_999
        self.assertFalse(self.h.pulse())
        self.now += 1
        self.assertTrue(self.h.pulse())
        self.assertEqual(self.node.messages[1], [11611085862134630030, 2, self.now])

    def test_no_background_or_catchup_renewal(self):
        self.h.pulse()
        self.now += 1_000_000_000
        self.assertEqual(len(self.node.messages), 1)
        self.h.pulse()
        self.assertEqual(len(self.node.messages), 2)
        self.assertEqual(self.node.messages[-1][2], self.now)

    def test_clock_reversal_rejected(self):
        self.h.pulse()
        self.now -= 1
        with self.assertRaises(ValueError):
            self.h.pulse()

    def test_failed_publish_does_not_commit(self):
        self.node.fail = True
        with self.assertRaises(RuntimeError):
            self.h.pulse()
        self.assertEqual(self.h.sequence, 0)
        self.assertEqual(self.h.last_sent_ns, 0)

    def test_roles_have_distinct_topics(self):
        monitor = Node()
        PumpHeartbeat(monitor, '/can/main', 1, 'monitor', message_type=Message)
        self.assertEqual(self.node.topic, '/can/main/supervision_owner')
        self.assertEqual(monitor.topic, '/can/main/supervision_monitor')

    def test_close_stops_renewals(self):
        self.h.pulse()
        self.h.close()
        self.now += 10_000_000
        self.assertFalse(self.h.pulse())
        self.assertEqual(len(self.node.messages), 1)

    def test_invalid_binding_rejected(self):
        for bus, epoch, role in [('/elsewhere', 1, 'owner'), ('/can/main', True, 'owner'),
                                 ('/can/main', 0, 'owner'), ('/can/main', 2**64, 'owner'),
                                 ('/can/main', 1, 'shared')]:
            with self.assertRaises(ValueError):
                PumpHeartbeat(Node(), bus, epoch, role, message_type=Message)


if __name__ == '__main__':
    unittest.main()
