"""IPC, ownership and stopped-writer checks, without ROS or motor access."""
import hashlib
import os
from pathlib import Path
import signal
import struct
import sys
import tempfile
import time
import unittest

from onset_guard_heartbeat import Heartbeat, MAX_AGE_NS

BINARY = Path(sys.argv.pop(1)).resolve()
DIGEST = hashlib.sha256(BINARY.read_bytes()).hexdigest()


class HeartbeatTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name)/'heartbeat'
        self.handles = []

    def tearDown(self):
        for handle in reversed(self.handles):
            handle.close()
        self.temp.cleanup()

    def open(self, writer=False, pid=None, start=123):
        h = Heartbeat(BINARY, DIGEST, self.path, pid or os.getpid(), start, writer=writer)
        self.handles.append(h)
        return h

    def test_age_identity_permissions_and_close(self):
        w = self.open(True)
        r = self.open()
        with self.assertRaises(RuntimeError): r.check(1)
        w.beat(1_000_000_000)
        r.check(1_000_000_000)
        r.check(1_000_000_000+MAX_AGE_NS-1)
        for now in [999_999_999, 1_000_000_000+MAX_AGE_NS]:
            with self.assertRaises(RuntimeError): r.check(now)
        with self.assertRaises(RuntimeError): r.beat(1_000_000_001)
        for stamp in [1, 1_000_000_000]:
            with self.assertRaises(RuntimeError): w.beat(stamp)
        for stamp in [0, -1, 2**64, True, 1.5]:
            with self.assertRaises(ValueError): w.beat(stamp)
        for pid, start in [(os.getpid()+1,123), (os.getpid(),124)]:
            with self.assertRaises(OSError): self.open(pid=pid,start=start)
        with self.assertRaises(OSError): self.open(True)
        w.close()
        with self.assertRaises(RuntimeError): r.check(1_000_000_001)

    def test_bad_files(self):
        with self.assertRaises(OSError): self.open()
        self.path.write_bytes(b'\0'*4096)
        self.path.chmod(0o600)
        with self.assertRaises(OSError): self.open()
        self.path.unlink()
        w = self.open(True)
        w.beat(100)
        self.path.chmod(0o644)
        with self.assertRaises(OSError): self.open()
        self.path.chmod(0o600)
        link = self.path.with_name('link')
        os.link(self.path, link)
        with self.assertRaises(OSError): self.open()
        link.unlink()
        # An already-open mapping cannot be redirected by replacing its path.
        r = self.open()
        original = self.path.with_name('original')
        self.path.rename(original)
        self.path.symlink_to(original)
        with self.assertRaises(OSError): self.open()
        r.check(100)
        self.path.unlink()
        self.path.write_bytes(b'\0'*8)
        self.path.chmod(0o600)
        with self.assertRaises(OSError): self.open()

    def test_mutated_header_and_backwards_timestamp(self):
        w = self.open(True)
        r = self.open()
        w.beat(100)
        r.check(100)
        with self.path.open('r+b') as f:
            f.seek(32); f.write(struct.pack('=Q',99))
        with self.assertRaises(RuntimeError): r.check(100)
        with self.path.open('r+b') as f:
            f.seek(0); f.write(struct.pack('=Q',0))
        with self.assertRaises(RuntimeError): r.check(100)
        with self.assertRaises(RuntimeError): w.beat(101)

    def test_cross_process_and_paused_writer(self):
        read_fd, write_fd = os.pipe()
        pid = os.fork()
        if pid == 0:
            os.close(read_fd)
            try:
                w = self.open(True)
                w.beat(time.monotonic_ns())
                os.write(write_fd,b'1')
                while True:
                    w.beat(time.monotonic_ns())
                    time.sleep(.0001)
            except BaseException:
                os._exit(1)
        os.close(write_fd)
        try:
            self.assertEqual(os.read(read_fd,1),b'1')
            r = self.open(pid=pid)
            end = time.monotonic()+.1
            while time.monotonic()<end:
                r.check()
            self.assertGreater(r.reads,100)
            os.kill(pid,signal.SIGSTOP)
            self.assertEqual(os.waitpid(pid,os.WUNTRACED)[0],pid)
            time.sleep(.006)
            with self.assertRaises(RuntimeError): r.check()
        finally:
            os.close(read_fd)
            os.kill(pid,signal.SIGKILL)
            os.waitpid(pid,0)


if __name__ == '__main__':
    unittest.main()
