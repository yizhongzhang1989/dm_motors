import errno
import json
import os
import time
import unittest
from post_stop_events import EventPipe
from post_stop_lifecycle import ReaderWatch


class EventPipeTests(unittest.TestCase):
    def setUp(self):
        self.read_fd,self.write_fd = os.pipe()
        os.set_blocking(self.read_fd,False)
        self.events = EventPipe(self.write_fd)

    def tearDown(self):
        for fd in (self.read_fd,self.write_fd):
            if fd is not None: os.close(fd)

    def drain(self):
        data=b''
        while True:
            try: data+=os.read(self.read_fd,65536)
            except BlockingIOError: return data

    def fill(self):
        while True:
            try: os.write(self.write_fd,b'x'*self.events.atomic_limit)
            except BlockingIOError: return

    def test_saturated_pipe_does_not_block_capture_or_increment_sequence(self):
        self.fill()
        started=time.monotonic()
        for i in range(1000):
            self.assertFalse(self.events.heartbeat(100+i,{'1':100,'2':100,'3':100}))
        self.assertLess(time.monotonic()-started,.5)
        self.assertEqual(self.events.sequence,0)
        self.assertEqual(self.events.snapshot()['counts']['HEARTBEAT'],
                         dict(attempted=1000,sent=0,blocked=1000,failed=0))
        self.drain()
        self.assertTrue(self.events.heartbeat(1100,{'1':1100,'2':1100,'3':1100}))
        value=json.loads(self.drain())
        self.assertEqual((value['sequence'],value['time_ns']),(1,1100))

    def test_critical_startup_notification_cannot_be_deferred(self):
        self.fill()
        for kind in ('READY','WATCHED'):
            with self.assertRaisesRegex(RuntimeError,'Required observer event unavailable'):
                self.events.send(dict(type=kind,time_ns=10),required=True)
        self.drain()
        self.assertEqual(self.drain(),b'')

    def test_failure_notification_and_closed_reader_never_block(self):
        self.fill()
        self.assertFalse(self.events.send(dict(type='FAILURE',error='capture failed')))
        os.close(self.read_fd);self.read_fd=None
        self.assertFalse(self.events.heartbeat(100,{}))
        self.assertEqual(self.events.snapshot()['counts']['HEARTBEAT']['failed'],1)

    def test_oversized_event_cannot_partially_corrupt_stream(self):
        self.assertFalse(self.events.send(dict(type='FAILURE',error='x'*self.events.atomic_limit)))
        self.assertEqual(self.drain(),b'')
        self.assertTrue(self.events.send(dict(type='READY',time_ns=1),required=True))
        self.assertEqual(json.loads(self.drain())['type'],'READY')

    def test_pending_old_event_keeps_timestamp_and_is_rejected_by_parent(self):
        watch=ReaderWatch()
        watch.receive(dict(type='READY',time_ns=1),1)
        watch.begin(2)
        watch.receive(dict(type='WATCHED',sent_ns=2,time_ns=3,latest_rx={'1':3,'2':3,'3':3}),3)
        self.events.heartbeat(4,{'1':4,'2':4,'3':4})
        old=json.loads(self.drain())
        with self.assertRaisesRegex(RuntimeError,'event20ms'):
            watch.receive(old,20_000_004)
        with self.assertRaisesRegex(RuntimeError,'heartbeat20ms'):
            watch.check(20_000_004,True,False)

    def test_successful_messages_remain_atomic_and_contiguous(self):
        for i in range(20):
            self.assertTrue(self.events.heartbeat(100+i,{}))
        rows=[json.loads(line) for line in self.drain().splitlines()]
        self.assertEqual([r['sequence'] for r in rows],list(range(1,21)))
        self.assertTrue(self.events.snapshot()['uninterrupted'])

if __name__=='__main__':unittest.main(verbosity=2)
