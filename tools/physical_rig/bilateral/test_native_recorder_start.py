"""Private-domain acquisition regression; fake subscribers, no CAN or motor node."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest


@pytest.mark.parametrize('plateau', [None, 2.])
def test_native_waits_for_named_recorder_and_records_sequence_one(tmp_path, plateau):
    binary = os.environ.get('DM_RIG_STREAM')
    if not binary:
        pytest.skip('Set DM_RIG_STREAM to the compiled native sender')
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    assert 1 <= domain <= 232 and domain != 143, 'A private nonzero ROS domain is required'
    assert os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'), 'Use the loopback DDS profile'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorRequest, MotorSetpoint

    rclpy.init()
    executor = SingleThreadedExecutor()
    driver = rclpy.create_node('motor_controller', namespace='/motor_3')
    observer = rclpy.create_node('unrelated_target_observer')
    for node in (driver, observer):
        executor.add_node(node)
    reliable = QoSProfile(depth=4096, reliability=ReliabilityPolicy.RELIABLE)
    controls, delivered = [], []
    subscriptions = [
        driver.create_subscription(MotorSetpoint, '/motor_3/target', delivered.append, reliable),
        driver.create_subscription(MotorRequest, '/motor_3/control', controls.append, reliable),
        observer.create_subscription(MotorSetpoint, '/motor_3/target', lambda _: None, reliable),
    ]
    output = tmp_path / 'recording'
    output.mkdir()
    commands, summary = tmp_path / 'commands.jsonl', tmp_path / 'summary.json'
    sender = recorder = None
    events, buffer = [], bytearray()

    def pump():
        executor.spin_once(timeout_sec=.001)
        if sender is not None:
            try:
                buffer.extend(os.read(sender.stdout.fileno(), 65536))
            except BlockingIOError:
                pass
            while b'\n' in buffer:
                line, _, rest = buffer.partition(b'\n')
                buffer[:] = rest
                events.append(json.loads(line))

    def until(predicate, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            pump()
            if predicate():
                return
        raise AssertionError(f'Native acquisition timed out; events={events}')

    try:
        with (tmp_path / 'sender.log').open('w') as error:
            options = [] if plateau is None else ['--protocol', 'release', '--release-plateau', str(plateau)]
            sender = subprocess.Popen([binary, '0', '.3', '20', '.6', 'isolated_recorder_regression',
                                       str(commands), str(summary)] + options,
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=error)
        os.set_blocking(sender.stdout.fileno(), False)
        until(lambda: driver.count_publishers('/motor_3/target') > 0, 3.)
        deadline = time.monotonic() + 1.
        while time.monotonic() < deadline:
            pump()
        # A driver and unrelated observer must not authorize acquisition.
        assert not events and not delivered
        with (tmp_path / 'recorder.log').open('w') as error:
            recorder = subprocess.Popen([sys.executable, str(Path(__file__).with_name('record_only.py')),
                                         '--output', str(output)],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=error)
        until(lambda: any(e['type'] == 'READY' for e in events), 5.)
        sender.stdin.write(b'GO\n')
        sender.stdin.flush()
        until(lambda: sender.poll() is not None, 10.)
        pump()
        assert sender.returncode == 0, (tmp_path / 'sender.log').read_text()
        result = json.loads(summary.read_text())
        assert result['success']
        if plateau is not None:
            assert result['protocol_version'] == 3 and result['release_plateau'] == plateau
            data = [json.loads(line) for line in commands.read_text().splitlines()]
            first = next(i for i, row in enumerate(data) if row['phase'] == 'release_neutral')
            assert 2.55 <= data[first]['elapsed'] <= 2.56
            assert data[-1]['elapsed'] - data[first]['elapsed'] >= 5.
            assert all(row['kp'] == 20. and row['kd'] == .6 for row in data[:first])
            assert all(all(row[k] == 0. for k in ('q', 'v', 'kp', 'kd', 'torque')) for row in data[first:])
        recorder.stdin.write(b'FINISH\n')
        recorder.stdin.flush()
        recorder.wait(timeout=3.)
        expected = [json.loads(line)['sequence'] for line in commands.read_text().splitlines()]
        actual = [json.loads(line)['sequence'] for line in (output / 'targets.jsonl').read_text().splitlines()]
        assert expected[0] == 1 and len(expected) > 1000
        assert actual == expected
        assert [m.sequence for m in delivered] == expected
        assert all(m.operation == MotorRequest.NEUTRAL for m in controls)
        # This fixture deliberately provides no feedback/state streams. It must
        # not be misclassified as a qualified hardware acquisition.
        assert not json.loads((output / 'recorder-result.json').read_text())['qualified']
    finally:
        for process in (sender, recorder):
            if process is not None:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=3.)
                for stream in (process.stdin, process.stdout):
                    stream.close()
        del subscriptions
        executor.shutdown()
        for node in (driver, observer):
            node.destroy_node()
        rclpy.shutdown()
