"""Bounded private source acquisition transport. No motor publishers."""
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import socket
import select
import struct
import time

HEADER = struct.Struct('<4sQQII')
MAGIC = b'ACQ1'
MAX_PAYLOAD = 65536
MAX_PACKETS = 32768
MAX_BYTES = 32 * 1024 * 1024


def catalog(prefix):
    bus = prefix + '/can/main'
    rows = [('Frame', bus+'/wire_tx', 8192, 'best', 'volatile'),
            ('Frame', bus+'/rx', 8192, 'best', 'volatile'),
            ('Status', bus+'/status', 16, 'reliable', 'transient')]
    for axis in (1, 2, 3):
        topic = prefix+'/motor_'+str(axis)
        rows.extend([('MotorState', topic+'/state', 1, 'best', 'volatile'),
                     ('MotorReply', topic+'/control_result', 8192, 'reliable', 'volatile')])
    for axis in (1, 3):
        rows.append(('MotorOutputPositionObservation', prefix+'/motor_'+str(axis)+
                     '/output_position_observation', 8192, 'best', 'volatile'))
    return rows


def encode(sequence, received, index, payload):
    if not (type(sequence) is int and sequence > 0 and type(received) is int and received > 0 and
            type(index) is int and 0 <= index < 11 and 0 < len(payload) <= MAX_PAYLOAD):
        raise ValueError('Invalid acquisition packet')
    return HEADER.pack(MAGIC, sequence, received, index, len(payload)) + payload


def decode(packet, previous, now):
    if len(packet) < HEADER.size:
        raise ValueError('Truncated acquisition header')
    magic, sequence, received, index, size = HEADER.unpack_from(packet)
    if (magic != MAGIC or sequence != previous+1 or not 0 < received <= now or
            index >= 11 or not 0 < size <= MAX_PAYLOAD or len(packet) != HEADER.size+size):
        raise ValueError('Invalid acquisition sequence, clock, topic or payload')
    return sequence, received, index, packet[HEADER.size:]


class Pending:
    def __init__(self):
        self.items = deque()
        self.bytes = self.peak_bytes = self.peak_packets = 0

    def append(self, packet, record):
        if len(self.items) >= MAX_PACKETS or self.bytes+len(packet) > MAX_BYTES:
            raise RuntimeError('Acquisition queue overflow')
        self.items.append((packet, record)); self.bytes += len(packet)
        self.peak_bytes = max(self.peak_bytes, self.bytes)
        self.peak_packets = max(self.peak_packets, len(self.items))

    def flush(self, connection, limit=64):
        for _ in range(limit):
            if not self.items:
                break
            packet, record = self.items[0]
            try:
                sent = connection.send(packet)
            except BlockingIOError:
                break
            if sent != len(packet):
                raise RuntimeError('Partial acquisition packet send')
            record['sent'] = time.monotonic_ns()
            self.items.popleft(); self.bytes -= len(packet)


def acknowledge_close(connection, timeout=.2):
    deadline = time.monotonic()+timeout
    while True:
        try:
            if connection.send(b'CLOSED') != 6:
                raise RuntimeError('Partial acquisition close acknowledgement')
            return time.monotonic_ns()
        except BlockingIOError:
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('Acquisition close acknowledgement timeout')
            select.select([], [connection], [], min(.01, remaining))


def close_connection(connection, previous, timeout=.2):
    if connection.send(b'CLOSE') != 5:
        raise RuntimeError('Partial acquisition close request')
    deadline = time.monotonic()+timeout
    discarded = []
    while True:
        remaining = deadline-time.monotonic()
        if remaining <= 0:
            raise TimeoutError('Acquisition close confirmation timeout')
        if not select.select([connection], [], [], min(.01, remaining))[0]:
            continue
        packet, _, flags, _ = connection.recvmsg(MAX_PAYLOAD+HEADER.size)
        now = time.monotonic_ns()
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            raise RuntimeError('Truncated acquisition close drain')
        if packet == b'CLOSED':
            return dict(ack_received=True, ack_at=now, terminal_received_sequence=previous,
                        terminal_discarded=discarded)
        sequence, received, index, payload = decode(packet, previous, now)
        previous = sequence
        discarded.append(dict(sequence=sequence, index=index, worker_received=received,
                              source_received=now, size=len(payload), sha256=hashlib.sha256(payload).hexdigest()))


class AcquisitionClient:
    def __init__(self, config, config_path, digest):
        from onset_guard_heartbeat import Heartbeat
        self.config = config
        self.directory = Path(config['coordination'])
        self.identity = json.loads((self.directory/'ACQUISITION-READY.json').read_text())
        identity = self.identity
        if identity['config_sha256'] != digest or identity['catalog'] != [list(v) for v in catalog(config['prefix'])]:
            raise ValueError('Acquisition configuration/catalog mismatch')
        expected = ['/usr/bin/python3', '-B', config['software']['ac_onset_acquisition.py']['path'],
                    'acquisition', config_path, digest]
        proc = Path('/proc')/str(identity['pid'])
        if (proc.joinpath('cmdline').read_bytes().split(b'\0')[:-1] != [os.fsencode(v) for v in expected] or
                proc.joinpath('stat').read_text().split(') ')[1].split()[19] != identity['start_ticks']):
            raise ValueError('Acquisition process identity mismatch')
        self.connection = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.connection.connect(str(self.directory/'ACQUISITION.sock'))
        pid, uid, _ = struct.unpack('3i', self.connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
        if pid != identity['pid'] or uid != os.getuid():
            self.connection.close(); raise ValueError('Acquisition peer credentials')
        self.connection.setblocking(False)
        binary = config['software']['heartbeat_binary']
        self.heartbeat = Heartbeat(binary['path'], binary['sha256'],
                                   self.directory/'ACQUISITION-HEARTBEAT.bin', pid, identity['start_ticks'])
        self.sequence = 0
        self.events = []
        self.fallback = None

    def take(self):
        packet, _, flags, _ = self.connection.recvmsg(MAX_PAYLOAD+HEADER.size)
        now = time.monotonic_ns()
        if not packet or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            raise RuntimeError('Acquisition disconnected or truncated')
        seq, received, index, payload = decode(packet, self.sequence, now)
        self.sequence = seq
        self.events.append(dict(sequence=seq, index=index, worker_received=received,
                                source_received=now, size=len(payload), sha256=hashlib.sha256(payload).hexdigest()))
        return index, payload

    def check(self):
        try:
            self.heartbeat.check()
        except RuntimeError as error:
            raise RuntimeError('Acquisition heartbeat failed: '+str(error)) from error

    def close(self):
        result = dict(identity=self.identity, received=self.sequence, events=self.events,
                      fallback=self.fallback, heartbeat=self.heartbeat.summary())
        try:
            result.update(close_connection(self.connection, self.sequence))
            result['close_sent'] = True
        except (OSError, ValueError, RuntimeError) as error:
            result['close_sent'] = False; result['close_error'] = repr(error)
        self.connection.close(); self.heartbeat.close()
        return result
