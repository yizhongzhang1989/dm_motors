"""Scripted V_BW transactions for an isolated FakeAxes controller test.

This supplies declared messages, not hardware or bandwidth measurements.
Import bilateral_fixture from the explicitly selected controller source first.
"""
import struct

from bilateral_fixture import FakeAxes
from dm_motor_interfaces.msg import MotorReply, MotorRequest


class BandwidthAxes(FakeAxes):
    def __init__(self, *args, measured_bandwidth, **kwargs):
        self.measured_bandwidth = measured_bandwidth
        self.bandwidth_transactions = []
        self._bandwidth_operations = {}
        self._next_bandwidth_operation = 1
        super().__init__(*args, **kwargs)

    def request(self, axis, request):
        if request.kind not in (MotorRequest.REGISTERS, MotorRequest.OPERATION_RESULT):
            return super().request(axis, request)
        assert not any(self.enabled), 'Bandwidth reads must precede enable'
        assert self.leased[axis] and request.token == f'fixture-token-{axis}'
        self.requests.append((request.kind, request.operation))
        reply = MotorReply()
        reply.header.stamp = self.node.get_clock().now().to_msg()
        reply.client_id, reply.request_id, reply.kind = request.client_id, request.request_id, request.kind
        reply.success = True
        if request.kind == MotorRequest.REGISTERS:
            assert not request.write and list(request.addresses) == [0x20]
            assert not request.raw_values
            operation = self._next_bandwidth_operation
            self._next_bandwidth_operation += 1
            self._bandwidth_operations[operation] = dict(
                axis=axis, client=request.client_id, polls=0,
                raw=struct.unpack('<I', struct.pack('<f', self.measured_bandwidth))[0])
            reply.operation_ids = [operation]
            reply.state = MotorReply.PENDING
        else:
            operation = request.operation_id
            record = self._bandwidth_operations[operation]
            assert record['axis'] == axis and record['client'] == request.client_id
            record['polls'] += 1
            reply.operation_id = operation
            reply.address = 0x20
            reply.state = MotorReply.PENDING if record['polls'] == 1 else MotorReply.CONFIRMED
            reply.raw_value = record['raw'] if reply.state == MotorReply.CONFIRMED else 0
        self.bandwidth_transactions.append(dict(
            axis=axis, kind=request.kind, request_id=request.request_id,
            operation=operation, state=reply.state, raw=reply.raw_value))
        self.reply_pub[axis].publish(reply)
