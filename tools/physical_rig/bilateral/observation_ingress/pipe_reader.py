"""Bounded typed ingress candidate. Never substitutes arrival time for RX time.

One spin dispatches at most one observation. All freshness/source/epoch/sensor
checks remain the supervisor's responsibility. EOF, corrupt IPC and child exit
raise; the supervising caller must route them through its ordinary STOP path.
"""
import hashlib
import os
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

HEADER = struct.Struct('<IIIIQQ')
MAGIC = 0x31384F43
CAPACITY = 4096


class Decoder:
    def __init__(self):
        self.pending = bytearray()
        self.sequence = 0
        self.latest_callback_ns = 0

    def feed(self, chunk):
        if len(self.pending) + len(chunk) > 2 * CAPACITY:
            raise RuntimeError('Observation IPC buffer overflow')
        self.pending.extend(chunk)

    def pop(self, now_ns):
        if len(self.pending) < HEADER.size:
            return None
        magic, size, axis, version, seq, stamp = HEADER.unpack_from(self.pending)
        if (magic != MAGIC or version != 1 or not 0 < size <= CAPACITY - HEADER.size
                or axis not in (1, 3) or seq != self.sequence + 1
                or not 0 < stamp <= now_ns or stamp < self.latest_callback_ns):
            raise RuntimeError('Observation IPC envelope/sequence/clock invalid')
        total = HEADER.size + size
        if len(self.pending) < total:
            return None
        payload = bytes(self.pending[HEADER.size:total])
        del self.pending[:total]
        self.sequence, self.latest_callback_ns = seq, stamp
        return axis, payload, dict(sequence=seq, callback_ns=stamp, parent_ns=now_ns)


class OutputObservationPipe:
    def __init__(self, binary, digest, callback):
        from rclpy.serialization import deserialize_message
        from dm_motor_interfaces.msg import MotorOutputPositionObservation
        if (sys.byteorder != 'little' or not Path(binary).is_absolute()
                or hashlib.sha256(Path(binary).read_bytes()).hexdigest() != digest):
            raise ValueError('Observation helper architecture/path/hash differs')
        self.deserialize, self.message_type = deserialize_message, MotorOutputPositionObservation
        self.callback, self.decoder = callback, Decoder()
        self.poll_may_have_work = False
        self.last_metadata = None
        self.p = subprocess.Popen([str(binary), '--parent', str(os.getpid())],
                                  stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                  start_new_session=True, bufsize=0)
        os.set_blocking(self.p.stdout.fileno(), False)

    def spin_once(self, timeout_sec=0.):
        if timeout_sec != 0.:
            raise ValueError('Only nonblocking observation polling supported')
        self.poll_may_have_work = False
        if self.p.poll() is not None:
            raise RuntimeError(f'Observation helper exited: {self.p.returncode}')
        row = self.decoder.pop(time.monotonic_ns())
        if row is None:
            try:
                chunk = os.read(self.p.stdout.fileno(), CAPACITY)
            except BlockingIOError:
                return
            if not chunk:
                raise RuntimeError('Observation IPC EOF')
            self.decoder.feed(chunk)
            row = self.decoder.pop(time.monotonic_ns())
        if row is None:
            return
        axis, payload, metadata = row
        message = self.deserialize(payload, self.message_type)
        if message.motor_id != axis:
            raise RuntimeError('Observation payload axis mismatch')
        self.last_metadata = metadata
        self.poll_may_have_work = True
        self.callback(axis, message)

    def close(self):
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGINT)
            try:
                self.p.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                self.p.terminate()
                try:
                    self.p.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    self.p.kill()
                    self.p.wait(timeout=1.)
        self.p.stdout.close()
        return dict(pid=self.p.pid, returncode=self.p.returncode,
                    records=self.decoder.sequence, pending_bytes=len(self.decoder.pending))
