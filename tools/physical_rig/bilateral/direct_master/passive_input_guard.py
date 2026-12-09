"""Passive-C evidence for direct master operation; no transport or actuation.

A caller must supply raw frames from its independently bound bus reader, retain
the existing A/B command, geometry, controller and STOP proofs, and act on every
latched failure. This component is not a hardware admission or a supervisor.
It forbids C excitation after a fresh, raw, disabled C acquisition. It does not
infer absence of mechanical load or human release from disabled motor status.
"""

class PassiveInputGuard:
    # C is electrically disabled and never receives a force-producing command.
    # Use the selected fresh-disabled20ms witness, not the active C loading
    # source's6ms computation input limit. A/B control protections are separate.
    FEEDBACK_LIMIT_NS = 20_000_000
    SPEED_LIMIT = 0.5
    TRAVEL_LIMIT = 0.4
    TORQUE_LIMIT = 0.8
    TEMPERATURE_LIMIT = 48
    STOP = bytes([255] * 7 + [253])
    STOP_IDS = (1, 2, 3, 257, 258, 259, 513, 514, 515, 769, 770, 771)
    OUTPUT_QUERY = bytes([3, 0, 51, 81, 0, 0, 0, 0])
    FEEDBACK_QUERY = bytes([3, 0, 204, 0, 0, 0, 0, 0])

    def __init__(self, *, epoch, initial_frame, observed_ns):
        if type(epoch) is not int or not 0 < epoch < 2**64:
            raise ValueError('Explicit uint64 bus epoch required')
        self.epoch = epoch
        self.failure = None
        self.last_observed_ns = None
        self.last_rx_ns = None
        self.origin = None
        self.samples = 0
        self.stop_frames = 0
        self.query_frames = 0
        self.start_ns = None
        if not self.feed(initial_frame, epoch=epoch, observed_ns=observed_ns):
            raise ValueError('Fresh disabled raw C acquisition required: ' + str(self.failure))
        if self.samples != 1:
            raise ValueError('Initial evidence must be one disabled C compact frame')
        self.start_ns = self.last_rx_ns

    def _fail(self, reason, observed_ns):
        if self.failure is None:
            self.failure = dict(reason=reason, observed_ns=observed_ns)
        return False

    def _clock(self, observed_ns):
        if self.failure is not None:
            return False
        if (type(observed_ns) is not int or observed_ns <= 0
                or self.last_observed_ns is not None and observed_ns < self.last_observed_ns):
            return self._fail('Invalid or reversed observation clock', None)
        self.last_observed_ns = observed_ns
        return True

    def feed(self, row, *, epoch, observed_ns):
        if not self._clock(observed_ns):
            return False
        if type(epoch) is not int or epoch != self.epoch:
            return self._fail('Bound bus epoch changed', observed_ns)
        if self.last_rx_ns is not None and observed_ns - self.last_rx_ns >= self.FEEDBACK_LIMIT_NS:
            return self._fail('C evidence expired before next receipt', observed_ns)
        try:
            stamp = row['received_steady']
            identifier = row['can_id']
            if (type(stamp) is not int or not 0 < stamp <= observed_ns
                    or type(identifier) is not int or not 0 <= identifier <= 2047
                    or type(row['length']) is not int or row['length'] != 8
                    or any(row[k] is not False for k in ('fd', 'error', 'extended', 'rtr'))
                    or type(row['data_hex']) is not str):
                return self._fail('Malformed raw frame or acquisition clock', observed_ns)
            data = bytes.fromhex(row['data_hex'])
            if len(data) != 8:
                return self._fail('Incomplete raw payload', observed_ns)
            kind = row['kind']
        except (KeyError, TypeError, ValueError):
            return self._fail('Incomplete raw frame evidence', observed_ns)
        if self.start_ns is not None and stamp < self.start_ns:
            # Delayed pre-entry evidence cannot establish freshness or issue a
            # new command; the caller's ordinary ordering proof remains needed.
            return self.tick(observed_ns)
        if kind == 'TX':
            if identifier in self.STOP_IDS and data == self.STOP:
                if identifier & 255 == 3:
                    self.stop_frames += 1
            elif identifier == 3:
                if data != self.STOP:
                    return self._fail('C excitation or non-STOP command in direct master mode', observed_ns)
                self.stop_frames += 1
            elif identifier == 2047:
                if data[0] == 3:
                    if data not in (self.OUTPUT_QUERY, self.FEEDBACK_QUERY):
                        return self._fail('C maintenance command is not a selected read query', observed_ns)
                    self.query_frames += 1
                elif data[0] not in (1, 2):
                    return self._fail('Unknown maintenance recipient', observed_ns)
            elif identifier not in (1, 2):
                return self._fail('Unknown raw TX identifier', observed_ns)
        elif kind == 'RX':
            if identifier != 0 or data[0] & 15 not in (1, 2, 3):
                return self._fail('Unknown raw RX identifier', observed_ns)
            axis = data[0] & 15
            register = data[0] in (1, 2, 3) and data[1] == 0 and data[2] in (51, 85, 170)
            if axis == 3 and not register:
                if self.last_rx_ns is not None and stamp <= self.last_rx_ns:
                    return self._fail('Repeated or reversed C acquisition', observed_ns)
                # The same compact mapping and limits as the selected rig.
                position = ((data[1] << 8) + data[2]) * 25 / 65535 - 12.5
                velocity = ((data[3] << 4) + (data[4] >> 4)) * 100 / 4095 - 50
                torque = (((data[4] & 15) << 8) + data[5]) * 20 / 4095 - 10
                if data[0] >> 4 != 0:
                    return self._fail('C is enabled or faulted', observed_ns)
                if (abs(velocity) > self.SPEED_LIMIT or abs(torque) > self.TORQUE_LIMIT
                        or max(data[6:]) >= self.TEMPERATURE_LIMIT):
                    return self._fail('Passive C speed, reported torque or temperature limit', observed_ns)
                if self.origin is not None and abs(position - self.origin) > self.TRAVEL_LIMIT:
                    return self._fail('Passive C travel limit', observed_ns)
                if observed_ns - stamp >= self.FEEDBACK_LIMIT_NS:
                    return self._fail('C acquisition arrived stale', observed_ns)
                # No rejected input advances the accepted acquisition state.
                if self.origin is None:
                    self.origin = position
                self.last_rx_ns = stamp
                self.samples += 1
        else:
            return self._fail('Unknown raw direction', observed_ns)
        return self.tick(observed_ns)

    def tick(self, observed_ns):
        if not self._clock(observed_ns):
            return False
        if self.last_rx_ns is None or observed_ns - self.last_rx_ns >= self.FEEDBACK_LIMIT_NS:
            return self._fail('No fresh disabled C acquisition', observed_ns)
        return True

    def report(self):
        return dict(feedback_limit_ns=self.FEEDBACK_LIMIT_NS, scope="passive_disabled_C", epoch=self.epoch, start_ns=self.start_ns, last_rx_ns=self.last_rx_ns,
                    native_origin=self.origin, samples=self.samples,
                    stop_frames=self.stop_frames, query_frames=self.query_frames,
                    failure=self.failure, passive_input_evidence=self.failure is None,
                    whole_operation_qualified=False, hardware_admission=False,
                    physical_release_or_zero_load_proven=False)
