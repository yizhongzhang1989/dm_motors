"""Bounded polling for fixed, synchronous feedback-only monitor nodes.

Each call dispatches at most one feedback callback. Direct takes avoid rebuilding
an executor wait set for each queued sample. Every fourth call, and on an empty
poll, delegates to the original executor so its QoS events and guard work remain
serviced. The caller still owns the time/count budgets and STOP checks.

FIFO is preserved per subscription; cross-topic ordering is round robin. This
adapter requires one thread, one executor and a fixed set of synchronous
subscriptions. It is not a general replacement for an rclpy executor.
"""
import inspect


class FeedbackReader:
    def __init__(self, executor, node, topics):
        subscriptions = list(node.subscriptions)
        if list(node.timers) or list(node.clients) or list(node.services):
            raise ValueError('Only fixed subscription-only nodes are supported')
        by_topic = {sub.topic_name: sub for sub in subscriptions}
        if (len(by_topic) != len(subscriptions) or set(by_topic) != set(topics)
                or len(topics) != len(set(topics)) or not topics):
            raise ValueError('Exact nonempty unique subscription topic set required')
        self.subscriptions = tuple(by_topic[topic] for topic in topics)
        if any(inspect.iscoroutinefunction(sub.callback) for sub in self.subscriptions):
            raise ValueError('Only synchronous callbacks supported')
        self.executor, self.node = executor, node
        self.next_index = 0
        self.until_executor = 4
        self.poll_may_have_work = False

    def spin_once(self, timeout_sec):
        if timeout_sec != 0.:
            raise ValueError('Only nonblocking polling is supported')
        self.poll_may_have_work = False
        self.until_executor -= 1
        if self.until_executor == 0:
            self.until_executor = 4
            # The executor can service a guard/QoS event without taking a
            # subscription. That is not evidence that its queues are empty.
            # The caller may probe again within its original work budgets.
            self.poll_may_have_work = True
            return self.executor.spin_once(timeout_sec=0.)
        for _ in self.subscriptions:
            sub = self.subscriptions[self.next_index]
            self.next_index = (self.next_index + 1) % len(self.subscriptions)
            group = sub.callback_group
            if not group.beginning_execution(sub):
                continue
            try:
                message = self.executor._take_subscription(sub)
                if message is not None:
                    sub.callback(message)
                    return
            finally:
                group.ending_execution(sub)
        self.until_executor = 4
        return self.executor.spin_once(timeout_sec=0.)

    def remove_node(self, node):
        if node is not self.node:
            raise ValueError('Unexpected node removal')
        return self.executor.remove_node(node)

    def shutdown(self, *args, **kwargs):
        return self.executor.shutdown(*args, **kwargs)
