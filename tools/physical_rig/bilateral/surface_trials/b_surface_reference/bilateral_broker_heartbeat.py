"""Broker lease renewed by the actual bilateral parent/monitor progress loop.

No timer or background thread: a blocked or dead process cannot keep its lease
alive. The broker owns the 20ms deadline and never rearms an expired session.
"""
import re
import os
import socket
import struct
from collections import deque
import time


class PumpHeartbeat:
    PERIOD_NS = 5_000_000

    def __init__(self, node, bus, epoch, role, *, clock=time.monotonic_ns, message_type=None):
        if (role not in ('owner', 'monitor') or type(epoch) is not int
                or not 0 < epoch < 2**64
                or not (bus == '/can/main' or re.fullmatch(r'/dwell_relative_private418_\d+_\d+_\d+/can', bus))):
            raise ValueError('Explicit broker namespace, uint64 epoch and independent role required')
        if message_type is None:
            from std_msgs.msg import UInt64MultiArray
            message_type = UInt64MultiArray
        datagram = os.environ.get('DM_PRIVATE_HEARTBEAT_DATAGRAM')
        physical = os.environ.get('DM_PHYSICAL_HEARTBEAT_DATAGRAM')
        self.physical_datagram = physical is not None
        if self.physical_datagram and (physical != 'dm-physical-datagram903-v1'
                or os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '0'
                or bus != '/can/main' or datagram is not None
                or os.environ.get('DM_PRIVATE_HEARTBEAT_QOS') is not None):
            raise ValueError('Explicit exact physical datagram heartbeat scope required')
        self.datagram_socket = None
        self.private_datagram = datagram is not None
        self.datagram_enabled = self.private_datagram or self.physical_datagram
        if self.datagram_enabled:
            if self.private_datagram and (datagram != 'dm-private-datagram897-v1' or os.environ.get('ROS_DOMAIN_ID') != '209'
                    or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or bus != '/can/main'
                    or os.environ.get('DM_PRIVATE_HEARTBEAT_QOS') is not None):
                raise ValueError('Explicit isolated private datagram heartbeat scope required')
            self.datagram_socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK | socket.SOCK_CLOEXEC)
            try:
                self.datagram_socket.connect('\0dm-private-supervision897-'+str(epoch)+'-'+role)
            except BaseException:
                self.datagram_socket.close()
                raise
        scope = os.environ.get('DM_PRIVATE_HEARTBEAT_QOS')
        self.private_best_effort = scope is not None
        qos = 1
        if self.private_best_effort:
            if (scope != 'dm-private-heartbeat891-v1' or os.environ.get('ROS_DOMAIN_ID') != '209'
                    or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
                raise ValueError('Explicit isolated private heartbeat QoS scope required')
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = None if self.datagram_enabled else node.create_publisher(message_type, bus+'/supervision_'+role, qos)
        self.publish_trace = deque(maxlen=512)
        self.publish_peak = None
        self.publish_attempts = 0
        self.message_type = message_type
        self.epoch, self.role, self.clock = epoch, role, clock
        self.sequence = 0
        self.last_sent_ns = 0
        self.last_seen_ns = 0
        self.closed = False

    def pulse(self):
        if self.closed:
            return False
        now = self.clock()
        if type(now) is not int or now <= 0 or now < self.last_seen_ns:
            raise ValueError('Finite monotonic nanosecond clock required')
        self.last_seen_ns = now
        if self.sequence and now-self.last_sent_ns < self.PERIOD_NS:
            return False
        if self.sequence >= 2**64-1:
            raise OverflowError('Heartbeat sequence exhausted')
        sequence = self.sequence+1
        message = struct.pack("<QQQ", self.epoch, sequence, now) if self.datagram_enabled else self.message_type(data=[self.epoch, sequence, now])
        begin, cpu = time.monotonic_ns(), time.thread_time_ns()
        self.publish_attempts += 1
        try:
            if self.datagram_enabled:
                # Kernel backpressure is an immediate error; never wait or create fresh timestamps elsewhere.
                if self.datagram_socket.send(message, socket.MSG_DONTWAIT | socket.MSG_NOSIGNAL) != len(message):
                    raise OSError('Incomplete private heartbeat datagram')
            else:
                self.publisher.publish(message)
        finally:
            end, cpu_end = time.monotonic_ns(), time.thread_time_ns()
            row = (sequence, now, begin, end, end-begin, cpu_end-cpu)
            self.publish_trace.append(row)
            if self.publish_peak is None or row[4] > self.publish_peak[4]:
                self.publish_peak = row
        self.sequence, self.last_sent_ns = sequence, now
        return True

    def close(self):
        self.closed = True
        if self.datagram_socket is not None:
            self.datagram_socket.close()

    def report(self):
        return dict(role=self.role, epoch=self.epoch, sequence=self.sequence,
                    last_sent_ns=self.last_sent_ns, period_ns=self.PERIOD_NS,
                    same_progress_loop=True, closed=self.closed,
                    private_best_effort=self.private_best_effort,
                    private_datagram=self.private_datagram,
                    physical_datagram=self.physical_datagram, datagram_enabled=self.datagram_enabled,
                    publish_attempts=self.publish_attempts, publish_peak=self.publish_peak,
                    publish_columns=["sequence", "progress_ns", "publish_begin_ns", "publish_end_ns", "wall_ns", "thread_cpu_ns"],
                    publish_trace=list(self.publish_trace))
