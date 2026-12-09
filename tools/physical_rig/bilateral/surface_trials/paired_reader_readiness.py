"""Observe every required reference-reader channel before the health check.

Discovery does not prove delivery. This barrier requires both, while the
collector retains its separate freshness/health checks and overall deadline.
"""
import time


class StartupReadiness:
    def __init__(self, node, publishers, subscriptions, received, axes):
        self.node = node
        self.publishers = publishers
        self.subscriptions = subscriptions
        self.received = received
        self.axes = axes
        self.samples = []
        self.ready_at = None
        self.graph_at = None

    def snapshot(self, refresh=True):
        now = time.monotonic()
        if refresh and (not self.samples or now - self.samples[-1]['at'] >= .05):
            control = {str(axis): pub.get_subscription_count()
                       for axis, pub in self.publishers.items()}
            graph = {sub.topic_name: self.node.count_publishers(sub.topic_name)
                     for sub in self.subscriptions}
            missing = ['control:' + axis for axis, count in control.items() if count <= 0]
            missing += ['publisher:' + topic for topic, count in graph.items() if count <= 0]
            if not missing and self.graph_at is None:
                self.graph_at = now
            row = dict(at=now, control_subscribers=control,
                       graph_publishers=graph, graph_missing=missing)
            self.samples.append(row)
        row = self.samples[-1] if self.samples else dict(graph_missing=['graph_not_observed'])
        missing = list(row['graph_missing'])
        missing += ['receive:' + role for role in ('TX', 'RX', 'status')
                    if role not in self.received]
        missing += ['feedback:' + str(axis) for axis in (1, 2, 3) if axis not in self.axes]
        return dict(at=now, missing=missing, first_received=dict(self.received),
                    feedback_axes=sorted(self.axes))

    def ready(self):
        ready = not self.snapshot()['missing']
        if ready and self.ready_at is None:
            self.ready_at = time.monotonic()
        return ready

    def report(self):
        # Cleanup must not issue a new ROS graph query which could mask the
        # original error or prevent the collector from destroying its node.
        final = self.snapshot(refresh=False)
        return dict(ready_at=self.ready_at, all_graph_publishers_at=self.graph_at,
                    graph_samples=self.samples, final=final,
                    graph_is_not_delivery_proof=True,
                    freshness_is_checked_separately=True)


def adapt_collector(source):
    """Apply only startup observation and reporting to the retained collector."""
    changes = [
        ("    rows=[]; checks=[]; requests=[]; replies=[]; wire=[]; latest={}; statuses=[]; warmups=[]",
         "    rows=[]; checks=[]; requests=[]; replies=[]; wire=[]; latest={}; statuses=[]; warmups=[]\n"
         "    first_received={}\n"
         "    def received(role):first_received.setdefault(role,time.monotonic())\n"
         "    def status_message(v):\n"
         "        received('status');statuses.append(dict(at=time.monotonic(),value=asdict(v)))\n"
         "    def motor_reply(axis,v):\n"
         "        received('reply:'+str(axis));replies.append(dict(axis=axis,at=time.monotonic_ns(),value=asdict(v)))"),
        ("    def frame(kind,v):\n", "    def frame(kind,v):\n        received(kind)\n"),
        ("node.create_subscription(Status,'/can/main/status',lambda v:statuses.append(dict(at=time.monotonic(),value=asdict(v)))",
         "node.create_subscription(Status,'/can/main/status',status_message"),
        ("lambda v,a=axis:replies.append(dict(axis=a,at=time.monotonic_ns(),value=asdict(v)))",
         "lambda v,a=axis:motor_reply(a,v)"),
        ("    def drain():\n",
         "    from paired_reader_readiness import StartupReadiness\n"
         "    readiness=StartupReadiness(node,pubs,subscriptions[:2]+[status_sub]+subscriptions[2:],first_received,latest)\n"
         "    def drain():\n"),
        ("        until(lambda:all(p.get_subscription_count()>0 for p in pubs.values()) and all(node.count_publishers(q.topic_name)>0 for q in subscriptions[2:]),5.)",
         "        until(readiness.ready,5.)"),
        ("        trace.close();node.destroy_node();after_error=None;after_ref=None",
         "        startup_readiness=readiness.report()\n"
         "        trace.close();node.destroy_node();after_error=None;after_ref=None"),
        ("capability_warmups=warmups,wire=support.ref(destination/'wire.jsonl.gz'),statuses=statuses,scope=",
         "capability_warmups=warmups,wire=support.ref(destination/'wire.jsonl.gz'),statuses=statuses,startup_readiness=startup_readiness,scope="),
    ]
    result = source
    for before, after in changes:
        if result.count(before) != 1:
            raise ValueError('Expected one collector startup binding: ' + before[:80])
        result = result.replace(before, after)
    inverse = result
    for before, after in reversed(changes):
        if inverse.count(after) != 1:
            raise ValueError('Ambiguous collector startup inverse')
        inverse = inverse.replace(after, before)
    if inverse != source:
        raise ValueError('Collector changes outside startup observation/reporting')
    return result
