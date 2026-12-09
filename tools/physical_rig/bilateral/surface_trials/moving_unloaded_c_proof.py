"""Derive a moving unloaded unloaded C proof from the frozen preparation/native guard.

No ROS or motor I/O. Parent and independent monitor each own a separate proof.
The caller must retain source/identity/raw torque/speed/travel and OffProof.
"""
import copy
from collections import deque
from withdrawn_target_reply import WithdrawnTargetReply

from unloaded_moving_release import Observation, ReleaseBinding, finite, PROTOCOL

NEUTRAL_DEADLINE = .004
FD_DEADLINE = .190
FD_REPLY_DEADLINE = .050


def derive(base):
    class MovingUnloadedProof(base.C26Proof):
        def __init__(self, *args, release_face, detect_motion=True, **kwargs):
            if release_face != 'unloaded':
                raise ValueError('Explicit unloaded protocol required')
            if type(detect_motion) is not bool:
                raise ValueError('Explicit boolean motion-selection mode required')
            super().__init__(*args, **kwargs)
            self.release_face = release_face
            self.detect_motion = detect_motion
            self.binding = None
            self.zero_candidate = None
            self.withdrawal_confirmed = None
            self.neutral_state_history = deque(maxlen=64)
            self.fd_state_evidence = None
            self.withdrawn_target = WithdrawnTargetReply(self.sources[3])

        @property
        def plan_end(self):
            return None if self.binding is None else self.binding.plan_end

        @property
        def fd_deadline(self):
            if self.binding is None or self.binding.event_time is None:
                return None
            return self.binding.event_time + FD_DEADLINE

        def observe_feedback(self, axis, row, now):
            if self.binding is None or self.failure:
                return None
            try:
                event = self.binding.witness.observe(Observation(axis, row['feedback_count'], row['receive_time'],
                    now, row['position'], row['absolute_position_valid'], row['target_active']),
                    select_event=self.detect_motion)
                self.binding.tick(now)
                self._advance_withdrawal(now)
                return event
            except (KeyError, TypeError, ValueError) as error:
                self.fail('Moving-release feedback witness: ' + str(error))
                return None

        def bind_release(self, event, now):
            if self.binding is None or self.failure:
                raise ValueError('Release binding requires healthy C START')
            try:
                result = self.binding.propose(event, now)
                self._advance_withdrawal(now)
                if self.failure:
                    raise ValueError(self.failure)
                return result
            except ValueError as error:
                self.fail('Moving-release event: ' + str(error))
                raise

        def notice_transition(self, now):
            if self.binding is None:
                self.fail('Source withdrawal before C START')
                return
            try:
                self.binding.transition(now)
            except ValueError as error:
                self.fail('Moving unloaded transition: ' + str(error))

        def awaiting_release_binding(self, now):
            if self.binding is None or self.failure or self.binding.first_transition is None:
                return False
            try:
                self.binding.tick(now)
            except ValueError as error:
                self.fail(str(error))
                return False
            return self.binding.verified is None

        def milestone(self, kind, sent, metadata=None):
            if kind == 'C_FD':
                if not finite(sent) or self.fd_fence is not None or not self.neutral_at_fence(sent) or \
                        sent < self.neutral_first + base.ZERO_HOLD or sent > self.fd_deadline:
                    raise ValueError('C FD requires event-bound zero100ms within190ms')
                self.fd_fence = sent
                return
            super().milestone(kind, sent, metadata)
            if kind == 'C_START':
                self.binding = ReleaseBinding(self.plan_started, self.release_face)

        def state(self, axis, row, now):
            if axis == 3 and self.binding is not None and row['phase'] == 2 and row['status'] == 1 and \
                    row['error'] == base.NEUTRAL_MARKER and row['output_inhibited'] and \
                    not row['active_source'] and not row['target_active']:
                self.notice_transition(now)
            super().state(axis, row, now)
            if axis == 3:
                if not finite(now) or (self.neutral_state_history and now < self.neutral_state_history[-1][0]):
                    self.fail('C state callback clock regression')
                    return
                self.neutral_state_history.append((now, self.neutral_state_valid(row)))

        def control_request(self, axis, row, now):
            if axis == 3 and row['client_id'] == self.sources[3] and row['kind'] == 2 and row['operation'] == 10:
                if row['request_id'] != 1 << 62 or row['valid_for'] != .05 or self.neutral_request is not None:
                    self.fail('Repeated or invalid selected source NEUTRAL')
                    return
                self.notice_transition(now)
                self.neutral_request = dict(copy.deepcopy(row), observed_at=now)
                self.bind_operation_replies()
                self._advance_withdrawal(now)
                return
            super().control_request(axis, row, now)

        def target(self, axis, row, now):
            super().target(axis, row, now)
            if axis == 3 and self.plan_started is not None and not self.failure:
                try:
                    self.withdrawn_target.target(row, now)
                    self._check_withdrawn_target(now)
                except (KeyError, TypeError, ValueError) as error:
                    self.fail('Withdrawn target evidence: ' + str(error))

        def target_reply(self, axis, row, now):
            if axis == 3 and row.get('success') is False and row.get('message') == WithdrawnTargetReply.MESSAGE:
                try:
                    event = None if self.binding is None else self.binding.event_time
                    self.withdrawn_target.defer(row, now, event)
                    self._check_withdrawn_target(now)
                except (KeyError, TypeError, ValueError) as error:
                    self.fail('Withdrawn target evidence: ' + str(error))
                return
            super().target_reply(axis, row, now)

        def _check_withdrawn_target(self, now):
            try:
                self.withdrawn_target.check(now, self.neutral_request, self.neutral_reply, self.withdrawal_confirmed)
            except (KeyError, TypeError, ValueError) as error:
                self.fail('Withdrawn target evidence: ' + str(error))

        def control_reply(self, axis, row, now):
            if axis == 3 and row['client_id'] == self.sources[3] and row['kind'] == 2 and row['request_id'] == 1 << 62:
                if row['request_id'] in self.operation_replies:
                    self.fail('Repeated selected source NEUTRAL reply')
                    return
                self.notice_transition(now)
            if axis == 3 and self.fd_request is not None and row['client_id'] == self.sources[3] and \
                    row['request_id'] == self.fd_request['request_id'] and now > self.fd_fence + FD_REPLY_DEADLINE:
                self.fail('Late C FD reply after fence+50ms')
            super().control_reply(axis, row, now)
            self._advance_withdrawal(now)

        def wire(self, frame, now):
            if frame['can_id'] == 3 and frame['length'] == 8 and not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')):
                raw = bytes(frame['data'][:8]).hex()
                stamp = frame['received_steady'] * 1e-9
                if stamp >= self.created:
                    if not finite(now) or stamp > now:
                        self.fail('Future C wire event')
                        return
                    # ENABLE sends a neutral tuple before FC and ARM. The base
                    # proof checks that preparation traffic; only frames sent
                    # at/after the actual plan START can witness withdrawal.
                    # Use the wire clock so a delayed preparation callback does
                    # not become the first post-START zero.
                    active_wire = self.plan_started is not None and stamp >= self.plan_started
                    if active_wire and raw == base.ZERO:
                        self.notice_transition(now)
                        if self.zero_candidate is None:
                            self.zero_candidate = dict(time=stamp, observed_at=now, data_hex=raw)
                    elif active_wire and self.zero_candidate is not None and not raw.startswith('ffffffffffffff'):
                        self.fail('Nonzero C tuple after first source zero')
                    if active_wire and raw == 'fffffffffffffffd' and (self.fd_deadline is None or stamp > self.fd_deadline):
                        self.fail('C raw FD exceeded event+190ms')
            super().wire(frame, now)
            self._advance_withdrawal(now)

        def _advance_withdrawal(self, now):
            self._check_withdrawn_target(now)
            if self.failure or self.binding is None or self.binding.event_time is None:
                return
            end = self.binding.event_time
            zero = self.zero_candidate
            if zero is not None:
                if not end <= zero['time'] <= end + NEUTRAL_DEADLINE or zero['observed_at'] > end + NEUTRAL_DEADLINE:
                    self.fail('Actual first C zero outside event+4ms evidence bound')
                    return
                self.neutral_first = zero['time']
            if self.withdrawal_confirmed is not None:
                return
            request, reply = self.neutral_request, self.neutral_reply
            if self.binding.verified is None or zero is None or request is None or reply is None:
                return
            try:
                if not all(type(value) is int and value > 0 for value in
                           (request['source_now_ns'], request['source_stamp_ns'], reply['source_stamp_ns'])):
                    raise TypeError('Invalid source clock fields')
                age = request['source_now_ns'] - request['source_stamp_ns']
                published = request['observed_at'] - age * 1e-9
                good = (request['client_id'] == reply['client_id'] == self.sources[3] and
                    request['kind'] == reply['kind'] == 2 and request['operation'] == 10 and
                    request['request_id'] == reply['request_id'] == 1 << 62 and request['valid_for'] == .05 and
                    reply['success'] is True and 0 <= age < 20_000_000 and
                    request['source_stamp_ns'] <= reply['source_stamp_ns'] and
                    end <= request['observed_at'] <= end + NEUTRAL_DEADLINE and
                    end <= reply['observed_at'] <= end + NEUTRAL_DEADLINE and
                    end <= published <= zero['time'] and now <= end + NEUTRAL_DEADLINE)
            except (KeyError, TypeError):
                good = False
            if not good:
                self.fail('Event-bound source request/ACK/publication evidence differs')
                return
            self.withdrawal_confirmed = dict(event_time=end, confirmed_at=now,
                request_seen=request['observed_at'], reply_seen=reply['observed_at'],
                source_publication=published, first_zero=copy.deepcopy(zero),
                independent_endpoint=copy.deepcopy(self.binding.verified))
            self._check_withdrawn_target(now)

        @staticmethod
        def neutral_state_valid(state):
            return bool(state is not None and
                state['phase'] == 2 and state['status'] == 1 and state['output_inhibited'] and
                state['error'] == base.NEUTRAL_MARKER and not state['active_source'] and not state['target_active'])

        def neutral_proved(self, now):
            return bool(self.failure is None and not self.withdrawn_target.pending and self.withdrawal_confirmed is not None and
                self.neutral_state_valid(self.states.get(3)) and
                0 <= now - self.state_time[3] < .1)

        def neutral_at_fence(self, sent):
            # The monitor can receive a newer State before the parent's earlier
            # fence notification. Use its own latest callback at/before that
            # fence, never a future callback or an older neutral fallback.
            if self.failure or self.withdrawn_target.pending or self.withdrawal_confirmed is None or self.withdrawal_confirmed['confirmed_at'] > sent:
                return False
            prior = next((item for item in reversed(self.neutral_state_history) if item[0] <= sent), None)
            self.fd_state_evidence = dict(fence=sent, prior_callback=prior,
                latest_callback=self.neutral_state_history[-1] if self.neutral_state_history else None,
                withdrawal_confirmed_at=self.withdrawal_confirmed['confirmed_at'])
            return bool(prior is not None and prior[1] and 0 <= sent - prior[0] < .1)

        def fd_due(self, now):
            return bool(self.fd_fence is None and self.neutral_proved(now) and
                        self.neutral_first + base.ZERO_HOLD <= now <= self.fd_deadline)

        def tick(self, now):
            if self.binding is None:
                return super().tick(now)
            try:
                self.binding.tick(now)
            except ValueError as error:
                self.fail(str(error))
            self._advance_withdrawal(now)
            if self.binding.event_time is not None:
                if now > self.binding.event_time + NEUTRAL_DEADLINE and self.withdrawal_confirmed is None:
                    self.fail('C zero and source ACK unproved by event+4ms')
                if now > self.fd_deadline and self.fd_wire is None:
                    self.fail('C raw FD unproved by event+190ms')
            if self.fd_fence is not None and now > self.fd_fence + FD_REPLY_DEADLINE and self.fd_reply is None:
                self.fail('C FD reply missing by fence+50ms')
            if now < self.plan_end and any(axis not in self.native_latest or
                    not 0 <= now - self.native_latest[axis]['rx_steady'] * 1e-9 < .02 for axis in (1, 3)):
                self.fail('Active native80 feedback stale')
                if self.native_stale_snapshot is None:
                    self.native_stale_snapshot = base._native_snapshot_json(dict(checked_at=now,
                        axes={str(axis): dict(latest=self.native_latest.get(axis),
                            installed_callback_time=self.native_installed_callback.get(axis)) for axis in (1, 3)}))
            if self.failure:
                raise RuntimeError(self.failure)

        def coverage(self):
            if self.binding is None or self.binding.verified is None:
                return dict(qualified=False, issues=['No independently bound moving unloaded endpoint'], axes={})
            duration = self.binding.event_time - self.plan_started
            phases = [p for p in base.PHASES if p < duration] + [duration]
            phase_windows = list(zip(phases, phases[1:]))
            if hasattr(base, 'LOAD_PHASES'):
                load_phases = [p for p in base.LOAD_PHASES if p < duration] + [duration]
                phase_windows.extend(zip(load_phases, load_phases[1:]))
            result, issues = {}, []
            for axis in (1, 3):
                windows = []
                for lo, hi in phase_windows:
                    begin, end = self.plan_started + lo, self.plan_started + hi
                    saved = [t for t in self.native_rows[axis] if begin <= t < end]
                    gaps = [saved[0] - begin, end - saved[-1]] + [b - a for a, b in zip(saved, saved[1:])] if saved else [float('inf')]
                    good = len(saved) >= .95 * (hi - lo) * 125 and max(gaps) <= .02
                    windows.append(dict(begin=lo, end=hi, samples=len(saved), max_gap=None if not saved else max(gaps), qualified=good))
                    if not good:
                        issues.append(f'Native80 axis{axis} moving unloaded phase{lo}:{hi}')
                result[str(axis)] = dict(identity=self.native_identity.get(axis), windows=windows,
                    invalid_rows_not_scored=self.native_invalid[axis])
            if self.failure:
                issues.append(self.failure)
            return dict(qualified=not issues, issues=issues, axes=result)

        def report(self):
            result = super().report()
            result.update(release_binding=None if self.binding is None else self.binding.report(),
                          withdrawal_confirmed=copy.deepcopy(self.withdrawal_confirmed),
                          fd_state_evidence=copy.deepcopy(self.fd_state_evidence),
                          event_relative_limits=dict(first_zero_and_source_ack=.004, raw_fd=.190, fd_reply=.050),
                          protocol=PROTOCOL, withdrawn_target_reply=self.withdrawn_target.report())
            return result

    return MovingUnloadedProof
