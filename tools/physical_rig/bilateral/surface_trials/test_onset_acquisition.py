import socket
import struct
import time
import threading
import unittest
from unittest.mock import patch
import onset_acquisition as a


class AcquisitionTests(unittest.TestCase):
    def test_close_drains_unread_packets_before_acknowledged_disconnect(self):
        source, worker = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        source.setblocking(False); worker.setblocking(False)
        errors = []
        for seq in range(1, 21):
            worker.send(a.encode(seq, 1, 0, bytes([seq])*128))
        def finish():
            try:
                deadline = time.monotonic()+1
                while True:
                    try:
                        self.assertEqual(worker.recv(32), b'CLOSE'); break
                    except BlockingIOError:
                        self.assertLess(time.monotonic(), deadline); time.sleep(.0001)
                a.acknowledge_close(worker)
            except BaseException as error: errors.append(error)
            finally: worker.close()
        thread = threading.Thread(target=finish); thread.start()
        try:
            result = a.close_connection(source, 0)
            self.assertTrue(result['ack_received'])
            self.assertEqual(result['terminal_received_sequence'], 20)
            self.assertEqual([v['sequence'] for v in result['terminal_discarded']], list(range(1, 21)))
        finally:
            source.close(); thread.join(timeout=1)
        self.assertFalse(thread.is_alive()); self.assertFalse(errors)

    def test_missing_close_acknowledgement_is_bounded(self):
        source, worker = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        source.setblocking(False); worker.setblocking(False)
        try:
            start = time.monotonic()
            with self.assertRaises(TimeoutError): a.close_connection(source, 0, timeout=.01)
            self.assertLess(time.monotonic()-start, .1)
        finally:
            source.close(); worker.close()

    def test_strict_packet_boundaries_and_chronology(self):
        packet = a.encode(1, 100, 10, b'payload')
        self.assertEqual(a.decode(packet, 0, 100), (1, 100, 10, b'payload'))
        cases = [packet[:-1], packet+b'x', b'', b'BAD!'+packet[4:],
                 a.encode(2, 100, 10, b'payload'), a.encode(1, 101, 10, b'payload'),
                 a.HEADER.pack(a.MAGIC, 1, 100, 11, 7)+b'payload',
                 a.HEADER.pack(a.MAGIC, 1, 100, 0, 0)]
        for value in cases:
            with self.subTest(value=value), self.assertRaises(ValueError):
                a.decode(value, 0, 100)
        with self.assertRaises(ValueError): a.decode(packet, 1, 100)
        for args in [(0, 1, 0, b'x'), (1, 0, 0, b'x'), (1, 1, 11, b'x'),
                     (1, 1, 0, b''), (1, 1, 0, b'x'*(a.MAX_PAYLOAD+1))]:
            with self.subTest(args=args[:3]), self.assertRaises(ValueError): a.encode(*args)

    def test_packet_and_byte_overflow_fail_without_silent_loss(self):
        with patch.object(a, 'MAX_PACKETS', 2):
            q = a.Pending(); q.append(b'a', {}); q.append(b'b', {})
            with self.assertRaises(RuntimeError): q.append(b'c', {})
            self.assertEqual([v[0] for v in q.items], [b'a', b'b'])
        with patch.object(a, 'MAX_BYTES', 3):
            q = a.Pending(); q.append(b'abc', {})
            with self.assertRaises(RuntimeError): q.append(b'd', {})
            self.assertEqual(q.bytes, 3)

    def test_real_nonblocking_backpressure_preserves_every_packet(self):
        tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            tx.setblocking(False); rx.setblocking(False)
            tx.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
            q = a.Pending(); records = []; expected = []
            for seq in range(1, 65):
                packet = a.encode(seq, 1, seq%11, bytes([seq])*512)
                record = {'sent': None}; records.append(record); expected.append(packet); q.append(packet, record)
            q.flush(tx); self.assertTrue(q.items)
            received = []; deadline = time.monotonic()+1
            while len(received) < len(expected):
                self.assertLess(time.monotonic(), deadline)
                try: received.append(rx.recv(2048))
                except BlockingIOError: pass
                q.flush(tx)
            self.assertEqual(received, expected)
            self.assertEqual(q.bytes, 0); self.assertFalse(q.items)
            self.assertTrue(all(v['sent'] is not None for v in records))
        finally:
            tx.close(); rx.close()


if __name__ == '__main__':
    unittest.main()
