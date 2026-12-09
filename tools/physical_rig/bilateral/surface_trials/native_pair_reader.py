"""Give both output-encoder subscriptions one nonblocking take before age checks.

A per-call wall budget must not make the second axis unavailable merely because
servicing the first callback exceeded that budget. This finite pair pass never
waits for a message, changes a timestamp or renews a heartbeat on another thread.
"""
class NativePairReader:
    def __init__(self, reader):
        if len(reader.subscriptions) != 2:
            raise ValueError('Exactly two native output subscriptions required')
        self.reader = reader
        self.maintenance_countdown = 4

    def __getattr__(self, name):
        return getattr(self.reader, name)

    def spin_pair(self, stop_requested):
        reader = self.reader
        start = reader.next_index
        reader.next_index = (start + 1) % 2
        callbacks = 0
        for offset in range(2):
            if stop_requested():
                return callbacks
            sub = reader.subscriptions[(start + offset) % 2]
            group = sub.callback_group
            if not group.beginning_execution(sub):
                continue
            try:
                message = reader.executor._take_subscription(sub)
                if message is not None:
                    sub.callback(message)
                    callbacks += 1
            finally:
                group.ending_execution(sub)
        # Retain bounded executor service for guard/QoS work after both lanes
        # have been visited. It may dispatch at most one additional callback.
        self.maintenance_countdown -= 1
        if self.maintenance_countdown == 0 and not stop_requested():
            self.maintenance_countdown = 4
            reader.executor.spin_once(timeout_sec=0.)
        return callbacks
