"""Finite polling adapter for fixed synchronous subscription-only monitor nodes.

Preserves each RMW queue's order and delegates the original take operation.
Uses round-robin reader selection; cross-topic order can differ from an executor.
The caller retains callback/time budgets and all control/STOP predicates.
This adapter does not dispatch QoS event callbacks or executor guard callbacks.
It is unsuitable for nodes with timers, clients, services or asynchronous work.
"""
import inspect


class DirectReader:
    def __init__(self, executor, node, topics):
        subscriptions = list(node.subscriptions)
        if list(node.timers) or list(node.clients) or list(node.services):
            raise ValueError('Only fixed subscription-only nodes are supported')
        by_topic = {s.topic_name:s for s in subscriptions}
        if len(by_topic) != len(subscriptions) or set(by_topic) != set(topics) or len(topics) != len(set(topics)):
            raise ValueError('Exact unique subscription topic set required')
        self.subscriptions = tuple(by_topic[t] for t in topics)
        if any(inspect.iscoroutinefunction(s.callback) for s in self.subscriptions):
            raise ValueError('Only synchronous callbacks supported')
        self.executor, self.node = executor, node
        self.next_index = 0

    def spin_once(self, timeout_sec):
        if timeout_sec != 0.:
            raise ValueError('Only nonblocking polling is supported')
        for _ in self.subscriptions:
            sub = self.subscriptions[self.next_index]
            self.next_index = (self.next_index+1) % len(self.subscriptions)
            message = self.executor._take_subscription(sub)
            if message:
                sub.callback(message)
                return

    def remove_node(self, node):
        if node is not self.node:
            raise ValueError('Unexpected node removal')
        return self.executor.remove_node(node)

    def shutdown(self, *args, **kwargs):
        return self.executor.shutdown(*args, **kwargs)
