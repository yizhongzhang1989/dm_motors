"""Real ROS CDR parity, malformed input checks and saved-frame timing replay."""
import hashlib
import json
from pathlib import Path
import statistics
import struct
import sys
import time
import unittest

from can_bus.msg import Frame
from rclpy.serialization import serialize_message, deserialize_message
from rosidl_runtime_py.set_message import set_message_fields
from onset_frame_cdr import classic_frame


def fields(frame):
    return (frame.can_id, frame.channel, frame.extended, frame.rtr, frame.error,
            frame.fd, frame.brs, frame.length, bytes(frame.data), frame.received_steady)


def big_endian(frame):
    result = bytearray(b'\x00\x00\x00\x00')
    def put(alignment, fmt, *values):
        result.extend(b'\x00'*(-(len(result)-4) % alignment))
        result.extend(struct.pack('>'+fmt, *values))
    put(4, 'iI', frame.header.stamp.sec, frame.header.stamp.nanosec)
    encoded = frame.header.frame_id.encode()+b'\0'
    put(4, 'I', len(encoded)); result.extend(encoded)
    put(4, 'I', frame.can_id)
    put(1, 'BBBBBBB', frame.channel, frame.extended, frame.rtr, frame.error, frame.fd, frame.brs, frame.length)
    put(4, 'I', len(frame.data)); result.extend(frame.data)
    put(8, 'Q', frame.received_steady)
    return bytes(result)


class FrameCDRTest(unittest.TestCase):
    def frame(self):
        return Frame(can_id=1, length=8, data=list(range(8)), received_steady=3599481918018586)

    def test_real_ros_both_endians_header_alignment_and_uint64(self):
        for label in ['x'*i for i in range(32)]+['机器人', 'A机器人B', '']:
            for timestamp in (0, 3599481918018586, 2**64-1):
                original = self.frame(); original.header.frame_id=label
                original.header.stamp.sec=-1; original.header.stamp.nanosec=999999999
                original.received_steady=timestamp
                for payload in (serialize_message(original), big_endian(original)):
                    reference=deserialize_message(payload,Frame)
                    self.assertEqual(reference, original)
                    self.assertEqual(fields(classic_frame(payload)),fields(reference))

    def test_all_truncations_and_structural_corruption_fail(self):
        payload=serialize_message(self.frame())
        for size in range(len(payload)):
            with self.assertRaises((ValueError,TypeError)):classic_frame(payload[:size])
        mutations=[(0,b'\x01'),(1,b'\x03'),(2,b'\x01'),(8,struct.pack('<I',1000000000)),
                   (12,struct.pack('<I',0)),(12,struct.pack('<I',4097)),(16,b'x'),
                   (32,struct.pack('<I',7)),(32,struct.pack('<I',9))]
        for offset,replacement in mutations:
            changed=bytearray(payload);changed[offset:offset+len(replacement)]=replacement
            with self.assertRaises(ValueError):classic_frame(changed)
        with self.assertRaises(ValueError):classic_frame(payload+b'\0')
        original=self.frame();original.header.frame_id='a\0b'
        # The installed ROS Python conversion truncates at the first null;
        # its serialized payload is valid and must not be called corrupt.
        serialized=serialize_message(original)
        self.assertEqual(deserialize_message(serialized,Frame).header.frame_id,'a')
        self.assertEqual(fields(classic_frame(serialized)),fields(deserialize_message(serialized,Frame)))
        with self.assertRaises(ValueError):classic_frame(big_endian(original))
        original.header.frame_id='a';invalid_utf8=bytearray(serialize_message(original));invalid_utf8[16]=255
        with self.assertRaises(ValueError):classic_frame(invalid_utf8)

    def test_frame_envelope_metadata_is_never_ignored(self):
        for key,value in [('can_id',2048),('channel',1),('extended',True),('rtr',True),('error',True),('fd',True),('brs',True),('length',7)]:
            frame=self.frame();setattr(frame,key,value)
            with self.assertRaises(ValueError):classic_frame(serialize_message(frame))
        frame=self.frame();frame.data=list(range(7))
        with self.assertRaises(ValueError):classic_frame(serialize_message(frame))
        for offset in range(25,30):
            payload=bytearray(serialize_message(self.frame()));payload[offset]=2
            with self.assertRaises(ValueError):classic_frame(payload)

    def test_padding_is_not_payload(self):
        frame=self.frame();payload=bytearray(serialize_message(frame))
        for i in (17,18,19,31):payload[i]=0xA5
        self.assertEqual(fields(classic_frame(payload)),fields(deserialize_message(bytes(payload),Frame)))


def main():
    actual,output=sys.argv[1:]
    expected={'header','can_id','channel','extended','rtr','error','fd','brs','length','data','received_steady'}
    assert set(Frame.get_fields_and_field_types())==expected
    result=unittest.TextTestRunner().run(unittest.defaultTestLoader.loadTestsFromTestCase(FrameCDRTest))
    assert result.wasSuccessful()
    record=Path(actual);data=json.loads(record.read_text());rows=data['received']
    payloads=[];identity=hashlib.sha256()
    for row in rows:
        frame=Frame();set_message_fields(frame,row['value']);encoded=serialize_message(frame)
        decoded=classic_frame(encoded);assert fields(decoded)==fields(frame)
        # Full source-consumed fields and nanosecond identity, not just position.
        identity.update(struct.pack('<IQ',decoded.can_id,decoded.received_steady)+decoded.data)
        payloads.append(encoded)
    timings={}
    for name,decode in [('ros_deserialize',lambda data:deserialize_message(data,Frame)),('strict_cdr',classic_frame)]:
        samples=[];check=0
        for payload in payloads:
            begin=time.perf_counter_ns();frame=decode(payload);normalized=fields(frame);samples.append(time.perf_counter_ns()-begin)
            check^=normalized[-1]
        timings[name]=dict(median_ns=statistics.median(samples),p99_ns=sorted(samples)[int(.99*(len(samples)-1))],
                           maximum_ns=max(samples),total_ns=sum(samples),timestamp_xor=check)
    assert timings['ros_deserialize']['timestamp_xor']==timings['strict_cdr']['timestamp_xor']
    report=dict(passed=True,tests=result.testsRun,synthetic_positive_frames=210,actual_frames=len(payloads),frame_identity_sha256=identity.hexdigest(),
                input=dict(path=str(record),sha256=hashlib.sha256(record.read_bytes()).hexdigest()),schema=Frame.get_fields_and_field_types(),timings=timings,
                median_ratio=timings['ros_deserialize']['median_ns']/timings['strict_cdr']['median_ns'],hardware_io=False,
                scope='No ROS context or motor interfaces created. Real ROS serialization/deserialization parity for every saved frame plus both endians/header alignment/uint64 boundaries and corruptions. Timing includes decoding and consumed-field normalization in an ordinary process; excludes DDS take locks, scheduling, callback guards and publication. It cannot prove live source timing or usability.')
    with Path(output).open('x')as f:json.dump(report,f,indent=2)
    print({k:v for k,v in report.items()if k not in('input','schema','scope')})


if __name__=='__main__':main()
