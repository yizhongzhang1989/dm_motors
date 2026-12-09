"""Private guardian heartbeat; no per-read file/process I/O or motor commands."""
import ctypes
import hashlib
from pathlib import Path
import time

MAX_AGE_NS = 4_000_000


class Heartbeat:
    def __init__(self, binary, digest, path, pid, start, *, writer=False):
        if hashlib.sha256(Path(binary).read_bytes()).hexdigest() != digest:
            raise ValueError('Heartbeat binary digest')
        self.library = ctypes.CDLL(str(binary), use_errno=True)
        lib = self.library
        lib.onset_heartbeat_open.argtypes = [ctypes.c_char_p, ctypes.c_int,
                                            ctypes.c_uint64, ctypes.c_uint64]
        lib.onset_heartbeat_open.restype = ctypes.c_void_p
        lib.onset_heartbeat_read.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint64)]
        lib.onset_heartbeat_read.restype = ctypes.c_int
        lib.onset_heartbeat_write.argtypes = [ctypes.c_void_p, ctypes.c_uint64]
        lib.onset_heartbeat_write.restype = ctypes.c_int
        lib.onset_heartbeat_close.argtypes = [ctypes.c_void_p]
        lib.onset_heartbeat_close.restype = None
        self.handle = lib.onset_heartbeat_open(bytes(Path(path)), int(writer),
                                               self._integer(pid), self._integer(int(start)))
        if not self.handle:
            raise OSError(ctypes.get_errno(), 'Invalid guardian heartbeat', str(path))
        self.writer = writer
        self.reads = self.writes = self.maximum_age_ns = 0
        self.last_stamp = 0
        self._stamp = ctypes.c_uint64()

    @staticmethod
    def _integer(value):
        if type(value) is not int or not 0 < value < 2**64:
            raise ValueError('Positive uint64 required')
        return value

    def beat(self, stamp):
        if not self.handle or self.library.onset_heartbeat_write(self.handle, self._integer(stamp)):
            raise RuntimeError('Guardian heartbeat write rejected')
        self.writes += 1
        self.last_stamp = stamp

    def check(self, now_ns=None):
        if not self.handle or self.library.onset_heartbeat_read(self.handle, ctypes.byref(self._stamp)):
            raise RuntimeError('Guardian heartbeat identity invalid')
        stamp = self._stamp.value
        # Acquire first, then sample the clock: a concurrent beat cannot be in
        # the future merely because the caller sampled its clock too early.
        now = time.monotonic_ns() if now_ns is None else now_ns
        age = now-stamp
        if not stamp or not 0 <= age < MAX_AGE_NS or stamp < self.last_stamp:
            raise RuntimeError('Guardian heartbeat expired or invalid')
        self.reads += 1
        self.last_stamp = stamp
        self.maximum_age_ns = max(self.maximum_age_ns, age)
        return now

    def summary(self):
        return dict(writer=self.writer, reads=self.reads, writes=self.writes,
                    maximum_age_ns=self.maximum_age_ns, last_stamp=self.last_stamp,
                    maximum_permitted_age_ns=MAX_AGE_NS)

    def close(self):
        if self.handle:
            self.library.onset_heartbeat_close(self.handle)
            self.handle = None
