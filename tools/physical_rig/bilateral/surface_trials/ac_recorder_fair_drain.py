"""Bounded round-robin takes from existing recorder subscriptions.

No additional DDS readers, QoS edits or discarded samples. A take/callback is
not preemptible; measured elapsed time exposes any budget overshoot. First
nonempty take bounds host availability only, never DDS/device arrival time.
"""
import time


class FairDrain:
    def __init__(self, clock=time.monotonic, budget=.001, steps=64):
        if budget <= 0 or steps <= 0:
            raise ValueError('Positive drain bounds required')
        self.clock, self.budget, self.steps = clock, budget, steps
        self.entries = []
        self.cursor = 0
        self.calls = 0
        self.max_elapsed = 0.

    def add(self, subscription, callback, topic):
        if any(e['topic'] == topic for e in self.entries):
            raise ValueError('Repeated recorder subscription topic')
        self.entries.append(dict(subscription=subscription, callback=callback, topic=topic,
            polls=0, callbacks=0, last_empty=None, first_nonempty=None,
            previous_empty_before_first=None, last_poll=None, max_poll_gap=0.,
            max_take_elapsed=0., max_callback_elapsed=0.))

    def pump(self):
        if not self.entries:
            raise ValueError('No recorder subscriptions')
        start = self.clock(); empty = 0
        self.calls += 1
        for _ in range(self.steps):
            e = self.entries[self.cursor]
            self.cursor = (self.cursor+1) % len(self.entries)
            before = self.clock()
            if e['last_poll'] is not None:
                e['max_poll_gap'] = max(e['max_poll_gap'], before-e['last_poll'])
            e['last_poll'] = before; e['polls'] += 1
            sub = e['subscription']
            with sub.handle:
                item = sub.handle.take_message(sub.msg_type, sub.raw)
            taken = self.clock()
            e['max_take_elapsed'] = max(e['max_take_elapsed'], taken-before)
            if item is None:
                empty += 1; e['last_empty'] = taken
            else:
                empty = 0
                if e['first_nonempty'] is None:
                    e['first_nonempty'] = taken
                    e['previous_empty_before_first'] = e['last_empty']
                e['callback'](item[0])
                e['callbacks'] += 1
                e['max_callback_elapsed'] = max(e['max_callback_elapsed'], self.clock()-taken)
            elapsed = self.clock()-start
            if empty >= len(self.entries) or elapsed >= self.budget:
                break
        self.max_elapsed = max(self.max_elapsed, self.clock()-start)
        return empty >= len(self.entries)

    def report(self):
        return dict(calls=self.calls, max_elapsed=self.max_elapsed,
                    requested_budget=self.budget, maximum_takes=self.steps,
                    topics={e['topic']: {k:v for k,v in e.items()
                            if k not in ('topic','subscription','callback')} for e in self.entries},
                    scope='Same subscriptions and callbacks; finite fair takes. No DDS/device arrival timestamp inferred.')
