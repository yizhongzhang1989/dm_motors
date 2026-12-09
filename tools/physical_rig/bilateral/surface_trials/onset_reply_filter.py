"""Read only Header/client_id from the frozen ROS MotorReply CDR1 layout.

Selected replies still go through rosidl deserialization. Other replies are
preserved by the independent recorder without creating Python message trees in
the control loop. Unknown encodings or malformed prefixes fail closed.
"""
import struct


def reply_client(data):
    view = memoryview(data)
    if len(view) < 20 or bytes(view[:4]) not in (b'\x00\x00\x00\x00', b'\x00\x01\x00\x00'):
        raise ValueError('MotorReply CDR1 encapsulation required')
    endian = '<' if view[1] else '>'
    # Encapsulation(4), Header.stamp.sec(4), Header.stamp.nanosec(4).
    cursor = 12
    client = None
    for field in ('frame_id', 'client_id'):
        cursor = (cursor+3) & ~3
        if cursor+4 > len(view):
            raise ValueError('Truncated MotorReply string length')
        length = struct.unpack_from(endian+'I', view, cursor)[0]
        cursor += 4
        end = cursor+length
        if not length or end > len(view) or view[end-1] != 0:
            raise ValueError('Malformed MotorReply string')
        value = bytes(view[cursor:end-1]).decode('utf-8')
        if '\x00' in value:
            raise ValueError('Embedded null in MotorReply identity')
        if field == 'client_id':
            client = value
        cursor = end
    return client
