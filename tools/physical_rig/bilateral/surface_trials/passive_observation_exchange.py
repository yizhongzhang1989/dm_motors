"""Bounded joins for passive observation traffic from separate DDS topics.

A reply or sample alone never creates a window or permits actuation. The
original contract still validates requests, measurement windows and samples.
Each independent supervisor must own a separate instance of this join.
"""
import copy
import math

from ac_independent_exchange import exchange, source_clock


def require(ok, message):
    if not ok:
        raise ValueError(message)


class PassiveObservationExchange:
    MAX_WINDOWS = 4
    MAX_PENDING_SAMPLES = 8

    def __init__(self, gate):
        self.gate = gate
        self.requests = {}
        self.replies = {}
        self.joined = {}
        self.pending_samples = []
        self.reply_first_count = 0
        self.sample_first_count = 0

    def _identity(self, row):
        key = row['request_id']
        require(row['client_id'] == self.gate.observation_source
                and row['kind'] == 12 and type(key) is int and key > 0,
                'Foreign or malformed passive observation exchange')
        return key

    def request(self, row, now):
        key = self._identity(row)
        require(key not in self.requests and len(self.requests) < self.MAX_WINDOWS,
                'Repeated or excess passive observation request')
        published = source_clock(row, now)
        # Only the actually observed, fully validated request creates a window.
        self.gate.request_window(row, published)
        self.requests[key] = dict(row=copy.deepcopy(row), observed=now,
                                  published=published)
        self._join(key, now)
        self._samples(now)

    def reply(self, row, now):
        key = self._identity(row)
        require(self.gate.armed is not None, 'Passive observation reply before ARM')
        require(key not in self.replies and len(self.replies) < self.MAX_WINDOWS,
                'Repeated or excess passive observation reply')
        require(row['success'] is True, 'Passive observation reply failed')
        published = source_clock(row, now)
        self.replies[key] = dict(row=copy.deepcopy(row), observed=now,
                                 published=published)
        if key not in self.requests:
            self.reply_first_count += 1
        self._join(key, now)

    def _join(self, key, now):
        request = self.requests.get(key)
        reply = self.replies.get(key)
        if request is None or reply is None or key in self.joined:
            return
        deadline = request['published'] + .05
        require(math.isfinite(now) and now <= deadline
                and 0 <= now - reply['published'] < .020,
                'Passive observation join stale or beyond original reply deadline')
        # Source publication chronology, not callback order, establishes causality.
        require(exchange(request, reply, request['published'] - 1e-9, deadline),
                'Incomplete passive observation exchange')
        self.gate.window_reply(reply['row'], now)
        self.joined[key] = dict(request=copy.deepcopy(request),
                                reply=copy.deepcopy(reply), completed=now)

    def _has_window(self, row):
        stamp = row['requested_steady'] * 1e-9
        # Older contracts store only duration. The current qualified contract
        # separately stores its 2.05s session and 2s measurement duration.
        return any(w['requested'] <= stamp <= w['requested'] + w.get('session_duration', w['duration']) + .05
                   for w in self.gate.windows)

    def observation(self, row, now):
        # These checks apply even if the request has not reached this reader.
        require(self.gate.armed is not None and row['valid'] is True
                and row['state'] == 1 and not row['session_locked']
                and not row['device_sample_time_known'] and row['motor_id'] == 1
                and row['source_id'] == self.gate.observation_source
                and row['task_id'] == 0 and row['bus_epoch'] == self.gate.epoch
                and row['register_address'] == 81 and row['sensor'] == 'output_encoder'
                and type(row['output_position']) in (int, float)
                and math.isfinite(row['output_position']),
                'Foreign or invalid pending passive observation')
        stamps = [row[k] for k in ('requested_steady', 'tx_steady', 'rx_steady', 'completed_steady')]
        require(all(type(s) is int and s > 0 for s in stamps)
                and stamps == sorted(stamps) and stamps[-1] - stamps[0] < 20_000_000
                and math.isfinite(now) and 0 <= now - stamps[-1] * 1e-9 < .020,
                'Pending passive observation clock invalid or stale')
        require(not any(x['row']['rx_steady'] == row['rx_steady'] for x in self.pending_samples),
                'Repeated pending passive observation')
        if self._has_window(row):
            self.gate.observation(row, now)
            return
        require(len(self.pending_samples) < self.MAX_PENDING_SAMPLES,
                'Pending passive observation capacity exceeded')
        self.pending_samples.append(dict(row=copy.deepcopy(row), observed=now))
        self.sample_first_count += 1

    def _samples(self, now):
        remaining = []
        for sample in self.pending_samples:
            row = sample['row']
            require(0 <= now - row['completed_steady'] * 1e-9 < .020,
                    'Passive sample missing its actual request within20ms')
            if self._has_window(row):
                # Use resolution time: buffering cannot conceal a stale sample.
                self.gate.observation(row, now)
            else:
                remaining.append(sample)
        self.pending_samples = remaining

    def tick(self, now):
        require(math.isfinite(now), 'Invalid passive exchange clock')
        for key, reply in self.replies.items():
            if key not in self.joined:
                require(0 <= now - reply['published'] < .020,
                        'Passive reply missing its actual request within20ms')
        for key, request in self.requests.items():
            require(key in self.joined or now <= request['published'] + .05,
                    'Passive observation reply50ms missing')
        self._samples(now)

    def report(self):
        return dict(joined=len(self.joined), pending_replies=sum(k not in self.joined for k in self.replies),
                    pending_samples=len(self.pending_samples), reply_first_count=self.reply_first_count,
                    sample_first_count=self.sample_first_count, exchanges=copy.deepcopy(self.joined),
                    scope='Actual request/reply source chronology with original20ms freshness and50ms reply deadline; no synthesized requests or actuation authority')
