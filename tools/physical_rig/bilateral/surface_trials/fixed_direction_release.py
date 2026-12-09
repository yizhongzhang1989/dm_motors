"""Fixed endpoint evidence with an explicitly selected face and C direction.

This establishes a clock endpoint only. Raw zero, neutral hold, disable and
physical motion/contact evidence remain the caller's responsibility.
"""
import copy

from unloaded_moving_release import Observation, Trigger, finite, AUDITED_WINDOWS
from withdrawal_evidence_roles import validate_evidence_deadline


def derive_binding(*, protocol, face, direction_c):
    if (not isinstance(protocol, str) or not protocol or
            not isinstance(face, str) or not face or
            type(direction_c) is not int or direction_c not in (-1, 1)):
        raise ValueError('Explicit protocol, face and signed C direction required')
    selected_direction, selected_face = direction_c, face

    class Witness:
        def __init__(self, go_time):
            self.detector = Trigger(go_time, direction_c=selected_direction,
                                    windows=AUDITED_WINDOWS)

        def observe(self, observation, *, select_event=True):
            if type(select_event) is not bool:
                raise ValueError('Explicit boolean selection flag required')
            return self.detector.observe(observation, select_event=False)

    class ReleaseBinding:
        def __init__(self, go_time, face=selected_face, *,
                     direction_c=selected_direction, windows=AUDITED_WINDOWS,
                     evidence_deadline=.004):
            if (face != selected_face or type(direction_c) is not int or
                    direction_c != selected_direction or windows != AUDITED_WINDOWS):
                raise ValueError('Release binding differs from selected face/direction')
            self.evidence_deadline = validate_evidence_deadline(evidence_deadline)
            self.witness = Witness(go_time)
            self.go_time = self.last_clock = go_time
            self.proposal = self.proposal_arrival = self.verified = None
            self.first_transition = self.failure = None
            self.fallback = False

        @property
        def event_time(self):
            return self.go_time + 26. if self.fallback else None

        @property
        def plan_end(self):
            return self.go_time + 26.

        def fail(self, message):
            self.failure = self.failure or message
            raise ValueError(self.failure)

        def tick(self, now):
            if self.failure:
                raise ValueError(self.failure)
            if not finite(now) or now < self.last_clock:
                self.fail('Invalid fixed release binding clock')
            self.last_clock = now
            if now >= self.plan_end:
                self.fallback = True
                self.verified = dict(protocol=protocol, motion_witness=False,
                    contact_witness=False, started=self.go_time, endpoint=self.plan_end,
                    scope='Clock endpoint only; contact and physical recovery require independent evidence')
                if now > self.plan_end + self.evidence_deadline and self.first_transition is None:
                    self.fail('No source transition within fixed endpoint evidence deadline')
            return self.verified

        def transition(self, now):
            self.tick(now)
            if self.first_transition is None:
                if not self.plan_end <= now <= self.plan_end + self.evidence_deadline:
                    self.fail('Source transition outside fixed endpoint evidence deadline')
                self.first_transition = now

        def propose(self, event, now):
            self.fail('Motion-triggered release forbidden in fixed-input trial')

        def report(self):
            return copy.deepcopy(dict(protocol=protocol, proposal=None, proposal_arrival=None,
                verified=self.verified, first_transition=self.first_transition,
                event_time=self.event_time, fallback=self.fallback, failure=self.failure))

    return ReleaseBinding
