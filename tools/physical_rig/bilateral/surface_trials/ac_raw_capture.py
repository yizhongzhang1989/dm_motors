"""Bounded in-memory retention of independent raw IPC, flushed after stopping.

A local IPC sequence proves delivery by this helper, not DDS completeness.
Matched raw/typed acquisition and protected-window checks remain mandatory.
No ROS initialization, motor command, filesystem writes or hashing in append().
"""
import hashlib
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time

PACKET = struct.Struct('<IIQQIBBBB64s')
OBSERVED = struct.Struct('<Q')
RECORD_SIZE = OBSERVED.size + PACKET.size
MAGIC = 0x31585243
CAPACITY = 160000


def drain_closed_tail(raw, cutoff, *, clock=time.monotonic, pause=time.sleep):
    """Retain RX through an already completed stop endpoint before killing readers.

    This does not move the endpoint or extend its safety proof. Each axis must
    deliver a disabled compact sample acquired at/after the fixed endpoint.
    Missing interior data still fails the separate raw/typed audit.
    """
    if not math.isfinite(cutoff) or cutoff<=0 or set(raw)!= {'rx','tx'}:
        raise ValueError('Fixed completed endpoint and both raw readers required')
    if any(r.read_failure is not None or r.p.poll() is not None for r in raw.values()):
        return dict(skipped=True,reason='Raw reader already failed; retained prefix remains unqualified')
    cutoff_ns=math.ceil(cutoff*1e9)
    latest={a:0 for a in (1,2,3)};started=clock();deadline=started+.050

    def receive(row,now):
        data=row['data']
        if (row['can_id']!=0 or len(data)!=8 or data[0]&15 not in latest or
                data[1]==0 and data[2]in(0x33,0x55,0xaa)):
            return
        if row['length']!=8 or any(row[k]for k in('fd','error','extended','rtr')) or data[0]>>4:
            raise ValueError('Malformed or active RX after completed disabled tail')
        axis=data[0]&15
        if row['received_steady']<=latest[axis]:
            raise ValueError('Closing RX acquisition clock did not advance')
        latest[axis]=row['received_steady']

    while min(latest.values())<cutoff_ns:
        if clock()>=deadline:
            raise TimeoutError('Raw closing acquisition did not cover fixed endpoint within50ms')
        raw['rx'].drain(receive,max_frames=96,budget=.0006)
        raw['tx'].drain(lambda row,now:None,max_frames=96,budget=.0006)
        if min(latest.values())<cutoff_ns:pause(.0003)
    return dict(skipped=False,cutoff_ns=cutoff_ns,axis_latest_ns=latest,
                started=started,finished=clock(),deadline_seconds=.050,
                scope='Capture-only drain after stop proof; original protected endpoint unchanged')


def unpack(packet, expected_sequence):
    if len(packet) != PACKET.size:
        raise ValueError('Raw IPC packet size')
    magic, seq, rx, hdr, can_id, flags, length, size, reserved, data = PACKET.unpack(packet)
    if (magic != MAGIC or seq != expected_sequence or not rx or reserved or
            flags & ~31 or size > 64 or length > 64):
        raise ValueError('Raw IPC sequence or envelope malformed')
    return dict(can_id=can_id, received_steady=rx, source_stamp_ns=hdr,
                fd=bool(flags & 8), error=bool(flags & 4), extended=bool(flags & 1),
                rtr=bool(flags & 2), length=length, data=list(data[:size]))


class Capture:
    def __init__(self, path, capacity=CAPACITY):
        self.path = Path(path)
        if (not self.path.is_absolute() or not self.path.parent.is_dir() or self.path.exists()
                or type(capacity) is not int or not 1 <= capacity <= CAPACITY):
            raise ValueError('Capture requires a new absolute file and bounded capacity')
        self.capacity = capacity
        self.buffer = bytearray(capacity * RECORD_SIZE)
        self.count = self.last_observed = 0
        self.failure = None
        self.closed = False

    def append(self, packet, observed_ns):
        try:
            if self.closed or self.failure:
                raise ValueError('Capture already closed or failed')
            if self.count >= self.capacity:
                raise ValueError('Raw capture capacity exhausted')
            if type(observed_ns) is not int or observed_ns <= self.last_observed:
                raise ValueError('Raw capture observed clock did not advance')
            unpack(packet, self.count + 1)
            offset = self.count * RECORD_SIZE
            OBSERVED.pack_into(self.buffer, offset, observed_ns)
            self.buffer[offset + OBSERVED.size:offset + RECORD_SIZE] = packet
            self.count += 1
            self.last_observed = observed_ns
        except BaseException as error:
            self.failure = self.failure or repr(error)
            raise

    def finish(self):
        if self.closed:
            raise ValueError('Capture finish repeated')
        self.closed = True
        used = memoryview(self.buffer)[:self.count * RECORD_SIZE]
        # Called only by observer close, after its stopping observation ended.
        with self.path.open('xb') as stream:
            if stream.write(used) != len(used):
                raise OSError('Raw capture incomplete file write')
        result = dict(path=str(self.path), sha256=hashlib.sha256(used).hexdigest(),
                      bytes=len(used), records=self.count, record_size=RECORD_SIZE,
                      capacity=self.capacity, failure=self.failure, complete=self.failure is None,
                      format='little-endian observed_monotonic_ns:uint64 + original96byteIPC:v1',
                      scope='Delivered IPC packets only; DDS/raw-to-typed completeness requires separate audit.')
        used.release()
        self.buffer = None
        return result


def decode_capture(reference, kind):
    """Offline decoder validates retained packets and their immutable manifest."""
    if kind not in ('RX', 'TX') or not reference['complete'] or reference['failure'] is not None:
        raise ValueError('Raw capture is incomplete or kind invalid')
    data = Path(reference['path']).read_bytes()
    if (len(data) != reference['bytes'] or len(data) != reference['records'] * RECORD_SIZE
            or reference['record_size'] != RECORD_SIZE
            or hashlib.sha256(data).hexdigest() != reference['sha256']):
        raise ValueError('Raw capture file differs or is truncated')
    rows = []
    previous = 0
    for index in range(reference['records']):
        offset = index * RECORD_SIZE
        observed, = OBSERVED.unpack_from(data, offset)
        if observed <= previous:
            raise ValueError('Retained observation clock replay')
        previous = observed
        row = unpack(data[offset + OBSERVED.size:offset + RECORD_SIZE], index + 1)
        row.update(kind=kind, host_ns=observed, data_hex=bytes(row.pop('data')).hex())
        rows.append(row)
    return rows


class RawRxPipe:
    def __init__(self, binary, digest, record_path=None, capacity=CAPACITY):
        if (sys.byteorder != 'little' or not Path(binary).is_absolute()
                or hashlib.sha256(Path(binary).read_bytes()).hexdigest() != digest):
            raise ValueError('Raw helper architecture, path or executable hash differs')
        self.capture = Capture(record_path, capacity) if record_path is not None else None
        self.p = subprocess.Popen([str(binary), '--parent', str(os.getpid())], stdin=subprocess.DEVNULL,
                                  stdout=subprocess.PIPE, start_new_session=True, bufsize=0)
        self.fd = self.p.stdout.fileno()
        self.pending = bytearray()
        self.sequence = self.max_batch = 0
        self.first = self.latest = None
        self.read_failure = None
        os.set_blocking(self.fd, False)

    def drain(self, callback, should_stop=lambda: False, max_frames=96, budget=.0015):
        try:
            if self.p.poll() is not None:
                raise RuntimeError(f'Raw observer exited: {self.p.returncode}')
            begin = time.monotonic()
            n = 0
            while n < max_frames and time.monotonic()-begin < budget and not should_stop():
                if len(self.pending) < PACKET.size:
                    try:
                        chunk = os.read(self.fd, 96 * PACKET.size)
                    except BlockingIOError:
                        break
                    if not chunk:
                        raise RuntimeError('Raw observer pipe closed')
                    self.pending.extend(chunk)
                    if len(self.pending) < PACKET.size:
                        break
                packet = bytes(self.pending[:PACKET.size])
                row = unpack(packet, self.sequence + 1)
                now_ns = time.monotonic_ns()
                if self.capture is not None:
                    self.capture.append(packet, now_ns)
                del self.pending[:PACKET.size]
                self.sequence += 1
                now = now_ns * 1e-9
                self.first = now if self.first is None else self.first
                self.latest = now
                callback(row, now)
                n += 1
            self.max_batch = max(self.max_batch, n)
        except BaseException as error:
            self.read_failure = self.read_failure or repr(error)
            raise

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
                    self.p.kill(); self.p.wait(timeout=1.)
        self.p.stdout.close()
        capture = self.capture.finish() if self.capture is not None else None
        return dict(pid=self.p.pid, returncode=self.p.returncode, received=self.sequence,
                    max_batch=self.max_batch, first=self.first, last=self.latest,
                    read_failure=self.read_failure, capture=capture,
                    unconsumed_tail_bytes=len(self.pending))
