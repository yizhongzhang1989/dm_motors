"""AB recording-only copy of the pinned raw reader with a1MiB startup pipe.

Sequence checks, drain budgets and observer failure handling are unchanged.
The kernel buffer preserves bursts; it does not extend feedback-age, READY,
control, stop or recording-completion deadlines. No ROS or motor commands.
"""
import hashlib
import fcntl
import os
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

PACKET = struct.Struct('<IIQQIBBBB64s')
MAGIC = 0x31585243


class RawRxPipe:
    def __init__(self, binary, digest):
        if sys.byteorder != 'little' or not Path(binary).is_absolute() or hashlib.sha256(Path(binary).read_bytes()).hexdigest() != digest:
            raise ValueError('RX helper architecture, path or executable hash differs')
        self.p = subprocess.Popen([str(binary), '--parent', str(os.getpid())], stdin=subprocess.DEVNULL,
                                  stdout=subprocess.PIPE, start_new_session=True, bufsize=0, pipesize=1048576)
        self.fd = self.p.stdout.fileno()
        self.pipe_capacity = fcntl.fcntl(self.fd, fcntl.F_GETPIPE_SZ)
        self.pending = bytearray()
        self.sequence = 0
        self.max_batch = 0
        self.first = self.latest = None
        os.set_blocking(self.fd, False)

    def drain(self, callback, should_stop=lambda: False, max_frames=96, budget=.0015):
        if self.p.poll() is not None:
            raise RuntimeError(f'Raw RX observer exited: {self.p.returncode}')
        begin = time.monotonic()
        n = 0
        while n < max_frames and time.monotonic()-begin < budget and not should_stop():
            if len(self.pending) < PACKET.size:
                try:
                    chunk = os.read(self.fd, 96*PACKET.size)
                except BlockingIOError:
                    break
                if not chunk:
                    raise RuntimeError('Raw RX observer pipe closed')
                self.pending.extend(chunk)
                if len(self.pending) < PACKET.size:
                    break
            magic, seq, rx, hdr, can_id, flags, length, size, reserved, data = PACKET.unpack_from(self.pending)
            del self.pending[:PACKET.size]
            if magic != MAGIC or seq != self.sequence+1 or not rx or reserved or flags & ~31 or size>64:
                raise RuntimeError('Raw RX observer IPC sequence or envelope malformed')
            self.sequence = seq
            now = time.monotonic()
            self.first = now if self.first is None else self.first
            self.latest = now
            row = dict(can_id=can_id, received_steady=rx, source_stamp_ns=hdr, fd=bool(flags&8),
                       error=bool(flags&4), extended=bool(flags&1), rtr=bool(flags&2),
                       length=length, data=list(data[:size]))
            callback(row,now)
            n += 1
        self.max_batch = max(self.max_batch,n)

    def close(self):
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGINT)
            try:self.p.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                self.p.terminate()
                try:self.p.wait(timeout=1.)
                except subprocess.TimeoutExpired:self.p.kill();self.p.wait(timeout=1.)
        self.p.stdout.close()
        return dict(pid=self.p.pid, returncode=self.p.returncode, pipe_capacity=self.pipe_capacity, received=self.sequence,
                    max_batch=self.max_batch, first=self.first, last=self.latest)
