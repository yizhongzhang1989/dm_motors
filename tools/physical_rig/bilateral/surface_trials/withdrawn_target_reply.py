"""Account for one in-flight target rejected by the source NEUTRAL fence.

A rejection is provisional until the existing event-bound raw-zero/source-ACK
proof succeeds. This class never accepts a target, extends a deadline, or
authorizes an FD. All clocks below are observed clocks, not reconstructed ones.
"""
import copy
import math
from collections import OrderedDict


class WithdrawnTargetReply:
    MESSAGE = 'stale or replayed target from this publisher'
    DEADLINE = .004

    def __init__(self, source):
        self.source = source
        self.targets = OrderedDict()
        self.candidate = None
        self.confirmed = None

    @staticmethod
    def stamp(row):
        if 'source_stamp_ns' in row:
            value = row['source_stamp_ns']
        else:
            stamp = row['header']['stamp']
            if type(stamp['sec']) is not int or type(stamp['nanosec']) is not int or not 0 <= stamp['nanosec'] < 10**9:
                raise ValueError('Malformed target source stamp')
            value = stamp['sec'] * 10**9 + stamp['nanosec']
        if type(value) is not int or value <= 0:
            raise ValueError('Invalid source stamp')
        return value

    def target(self, row, now):
        sequence = row['sequence']
        if row['client_id'] != self.source or type(sequence) is not int or sequence <= 2:
            raise ValueError('Invalid active target identity')
        if sequence in self.targets or (self.targets and sequence <= next(reversed(self.targets))):
            raise ValueError('Repeated or regressed active target sequence')
        self.targets[sequence] = dict(stamp=self.stamp(row), observed_at=now)
        while len(self.targets) > 64:
            self.targets.popitem(last=False)

    def defer(self, row, now, event):
        sequence = row['target_sequence']
        if (self.candidate is not None or event is None or not math.isfinite(now) or
                not event <= now <= event + self.DEADLINE or
                row['client_id'] != self.source or row['request_id'] != sequence or
                type(sequence) is not int or sequence <= 2 or row['success'] is not False or
                row['message'] != self.MESSAGE):
            raise ValueError('Not a single event-bound stale target rejection')
        self.candidate = dict(sequence=sequence, reply_stamp=self.stamp(row),
                              observed_at=now, event=event)

    def check(self, now, request, reply, withdrawal):
        candidate = self.candidate
        if candidate is None or self.confirmed is not None:
            return
        end = candidate['event']
        if not math.isfinite(now) or now > end + self.DEADLINE:
            raise ValueError('Withdrawn target evidence missing by event+4ms')
        target = self.targets.get(candidate['sequence'])
        if target is None or request is None or reply is None:
            return
        request_stamp, reply_stamp = self.stamp(request), self.stamp(reply)
        if not (request['client_id'] == reply['client_id'] == self.source and
                request['request_id'] == reply['request_id'] == 1 << 62 and
                request['kind'] == reply['kind'] == 2 and request['operation'] == 10 and
                reply['success'] is True and
                target['stamp'] < request_stamp <= reply_stamp <= candidate['reply_stamp'] and
                0 < request_stamp - target['stamp'] <= 50_000_000 and
                target['observed_at'] <= end + self.DEADLINE and
                end <= request['observed_at'] <= end + self.DEADLINE and
                end <= reply['observed_at'] <= end + self.DEADLINE):
            raise ValueError('Stale target is not older than the accepted source NEUTRAL')
        if withdrawal is None:
            return
        if not (withdrawal['event_time'] == end and
                end <= withdrawal['first_zero']['time'] <= withdrawal['confirmed_at'] <= now <= end + self.DEADLINE):
            raise ValueError('Withdrawn target lacks original event-bound zero proof')
        self.confirmed = dict(copy.deepcopy(candidate), target=copy.deepcopy(target),
                              neutral_request_stamp=request_stamp, neutral_reply_stamp=reply_stamp,
                              confirmed_at=now, first_zero=copy.deepcopy(withdrawal['first_zero']))

    @property
    def pending(self):
        return self.candidate is not None and self.confirmed is None

    def report(self):
        return dict(candidate=copy.deepcopy(self.candidate), confirmed=copy.deepcopy(self.confirmed),
                    pending=self.pending, scope='One old target rejected after source NEUTRAL; original 4ms raw-zero/ACK proof required')
