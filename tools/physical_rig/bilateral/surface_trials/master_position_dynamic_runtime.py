"""Subscriptions and binding shared by the actual parent and monitor adapters."""
from pathlib import Path
import hashlib
import time
from master_position_dynamic_contract import DynamicSourceProof

ALGORITHM_SHA = '6e0c74ae6f9c8cfc7c5b1450a6a16ed2cc43a7d82024877726221fbafa662f7c'


def binding_from_monitor(config):
    clients = {v['axis']: v for v in config['bus_identity']['clients']}
    if set(clients) != {1, 2, 3}:
        raise ValueError('Complete ABC broker identity required')
    for axis, row in clients.items():
        if row['name'] != f'/motor_{axis}/motor_controller' or not row['token']:
            raise ValueError('Registered broker route changed')
    return dict(schema=1, source=config['c_source'], epoch=config['bus_identity']['epoch'],
                a_token=clients[1]['token'], c_token=clients[3]['token'],
                plan_sha=config['c_plan']['sha256'], algorithm_sha=ALGORITHM_SHA, prefix='')


def enable(proof, binding, plan_path):
    if proof.dynamic is not None or proof.sources[3] != binding['source'] or proof.bus_epoch != binding['epoch']:
        raise ValueError('C proof and dynamic source binding disagree')
    proof.dynamic = DynamicSourceProof(binding, Path(plan_path))


class DynamicChannels:
    def __init__(self, node, get_proof, binding, counter):
        from can_bus.msg import Frame, TxCompletion
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.get_proof, self.counter = get_proof, counter
        prefix = binding.get('prefix', '')
        bus = prefix + '/can' if prefix else '/can/main'
        self.topics = [bus + '/clients/' + binding['a_token'] + '/rx',
                       prefix + '/' + binding['source'] + '/master_reference', bus + '/tx_completed']
        best = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE)
        self.subscriptions = [
            node.create_subscription(Frame, self.topics[0], lambda m: self.receive('raw', m), best),
            node.create_subscription(String, self.topics[1], lambda m: self.receive('witness', m), reliable),
            node.create_subscription(TxCompletion, self.topics[2], lambda m: self.receive('completion', m), reliable)]

    def receive(self, kind, message):
        self.counter[0] += 1
        proof = self.get_proof()
        if proof is None or proof.dynamic is None:
            return
        if kind == 'completion' and message.frame.can_id != 3:
            return
        from rosidl_runtime_py.convert import message_to_ordereddict
        now = time.monotonic_ns()
        value = message.data if kind == 'witness' else message_to_ordereddict(message)
        getattr(proof.dynamic, kind)(value, now)
        if proof.dynamic.failure:
            proof.fail('Dynamic C source: ' + proof.dynamic.failure)


def derive(base):
    class DynamicC26Proof(base):
        def milestone(self, kind, sent, metadata=None):
            super().milestone(kind, sent, metadata)
            if self.dynamic is not None and kind == 'C_START':
                self.dynamic.start(round(metadata['started'] * 1e9), time.monotonic_ns())
                self._dynamic_failure()

        def control_request(self, axis, row, now):
            if (self.dynamic is not None and axis == 3 and row['client_id'] == self.sources[3]
                    and row['kind'] == 2 and row['operation'] == 10):
                header = row['header']['stamp']
                self.dynamic.withdraw(header['sec'] * 1_000_000_000 + header['nanosec'], round(now * 1e9))
                self._dynamic_failure()
            return super().control_request(axis, row, now)

        def _dynamic_failure(self):
            if self.dynamic is not None and self.dynamic.failure:
                self.fail('Dynamic C source: ' + self.dynamic.failure)

        def tick(self, now):
            if self.dynamic is not None:
                self.dynamic.tick(round(now * 1e9))
                self._dynamic_failure()
            return super().tick(now)

        def report(self):
            result = super().report()
            result['dynamic_master_reference'] = None if self.dynamic is None else self.dynamic.report()
            return result
    return DynamicC26Proof
