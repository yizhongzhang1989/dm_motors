"""Exercise the actual readonly sender, ROS serialization and both receivers.

Only the clock and publisher are replaced. Observer.__init__ is never called;
no rclpy initialization, DDS participant, core process or motor I/O is created.
Requires an explicitly synthetic passive fixture and preserves old failures.
"""
import argparse
import copy
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put


def check(spec, original_io, output):
    if spec.get('software_fixture') is not True:
        raise ValueError('Explicit software fixture required; never use a physical task')
    runtime = Path(spec['runtime'])/'supervisor'
    sys.path.insert(0, str(runtime))
    import passive_reference_io as current
    from passive_reference_proof import PassiveReferenceProof
    from passive_reference_contract import WINDOWS
    import rclpy
    from rclpy.serialization import serialize_message, deserialize_message
    from dm_motor_interfaces.msg import MotorRequest
    from builtin_interfaces.msg import Time
    from rosidl_runtime_py.convert import message_to_ordereddict
    assert not rclpy.ok()
    old_spec = importlib.util.spec_from_file_location('original_passive_io', original_io)
    original = importlib.util.module_from_spec(old_spec)
    old_spec.loader.exec_module(original)
    config = json.loads((Path(spec['root'])/'TASK-SPEC.json').read_text())
    checks = []

    def fixture(module):
        receivers = [PassiveReferenceProof(config, 99., role) for role in ('parent', 'monitor')]
        for proof in receivers:
            proof.armed = proof.gate.armed = 100.
        sender = module.Observer.__new__(module.Observer)
        sender.role = 'parent'; sender.c = copy.deepcopy(config)
        sender.proof = receivers[0]; sender.sequence = 1000; sender.Request = MotorRequest
        sender.requests = []; messages = []
        sender.pubs = {1: SimpleNamespace(publish=lambda msg: messages.append(serialize_message(msg)))}
        return sender, receivers, messages

    def publish(module, sender, messages, at):
        wall = round((900.+at)*1e9)
        stamp = Time(sec=wall//10**9, nanosec=wall % 10**9)
        sender.nodes = {'source': SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: stamp)))}
        previous = len(messages)
        with patch.object(module.time, 'monotonic', return_value=at):
            module.Observer.request_observation(sender)
        assert len(messages) == previous+1
        message = deserialize_message(messages[-1], MotorRequest)
        row = dict(message_to_ordereddict(message))
        row.update(source_stamp_ns=wall, source_now_ns=wall,
                   source_clock_before_ns=round(at*1e9), source_clock_after_ns=round(at*1e9))
        return row

    old_sender, old_receivers, old_messages = fixture(original)
    old_row = publish(original, old_sender, old_messages, 100.)
    assert old_row['duration'] == 2.05
    for role, proof in zip(('parent', 'monitor'), old_receivers):
        try:
            proof.control(1, old_row, 100.0001)
        except ValueError as error:
            assert str(error) == 'Passive-A observation is not an exact readonly request'
            checks.append(dict(role=role, case='old_actual_sender_reproduces_AC089', rejected=True))
        else:
            raise AssertionError('Old hardcoded request unexpectedly accepted')

    sender, receivers, messages = fixture(current)
    for index, (begin, end) in enumerate(WINDOWS):
        at = 100. if index == 0 else 100.09+begin
        row = publish(current, sender, messages, at)
        assert abs(row['duration']-([2.1, 2.05, 2.05, 2.05][index])) < 1e-12
        assert row['kind'] == 12 and row['addresses'] == [81] and not row['write']
        for role, proof in zip(('parent', 'monitor'), receivers):
            proof.control(1, copy.deepcopy(row), at+.0001)
            assert len(proof.gate.windows) == index+1
            assert proof.gate.windows[-1]['session_duration'] == row['duration']
            checks.append(dict(role=role, case='serialized_request_'+str(index), accepted=True,
                               measurement_duration=end-begin, session_duration=row['duration']))
            proof.gate.go = 100.09
    for role in ('parent', 'monitor'):
        sender.role = role; previous = len(messages)
        try:
            publish(current, sender, messages, 126.)
        except ValueError as error:
            expected = ('No undeclared passive observation session' if role == 'parent'
                        else 'Only parent may schedule passive reads')
            assert str(error) == expected
            assert len(messages) == previous
            checks.append(dict(role=role, case='no_extra_or_monitor_read_publication', rejected=True))
        else:
            raise AssertionError('Unexpected extra request publication')
    assert not rclpy.ok()
    result = dict(passed=True, checks=checks, source=reference(__file__),
                  actual_sender=reference(runtime/'passive_reference_io.py'),
                  original_sender=reference(original_io), actual_receiver=reference(runtime/'passive_reference_proof.py'),
                  actual_gate=reference(runtime/'passive_reference_contract.py'),
                  actual_ros_message_and_CDR_serialization=True, actual_proof_control_methods=True,
                  synthetic_fixture=True, no_ROS_initialization=True, hardware_admission=False,
                  scope='Actual request builder through real ROS message serialization to both proof.control methods. Clock/publisher and starting proof state are synthetic; no transport or live performance claim.')
    put(output, result)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spec', required=True, type=Path)
    parser.add_argument('--original-io', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = check(json.loads(args.spec.read_text()), args.original_io, args.output)
    print(json.dumps(dict(passed=result['passed'], cases=len(result['checks']))))
