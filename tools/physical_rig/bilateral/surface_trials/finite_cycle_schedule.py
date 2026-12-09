"""Offline contract for one event-driven contact/free/moving-release cycle.

This is a schedule selector, not a motor source or evidence verifier. A future
adapter must independently verify raw contact, held, free and motion evidence.
It must also retain the existing command envelope, physical guards, independent
STOP and actual-zero/disabled five-second audit. No hardware admission follows
from an action returned here. The static 837 source cannot execute this schedule.
"""
from dataclasses import dataclass
from enum import Enum
import math


class Action(str, Enum):
    SEEK = "seek_contact"
    HOLD = "freeze_loader_reference"
    WITHDRAW = "withdraw_loader"
    FREE = "score_first_free_window"
    WAIT_MOTION = "continue_withdrawal_wait_for_motion"
    REMOVE_C = "remove_C_input_keep_AB_closed_loop"
    STOP = "stop_failed_cycle"


@dataclass(frozen=True)
class IntervalProof:
    start: float
    end: float
    passed: bool


@dataclass(frozen=True)
class Evidence:
    sample_time: float
    contact_candidate: bool = False
    free_geometry: bool = False
    motion_witness: bool = False
    held: IntervalProof | None = None
    free: IntervalProof | None = None


@dataclass(frozen=True)
class Decision:
    action: Action
    reason: str
    window: tuple[float, float] | None = None


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


class Schedule:
    """One fixed GO deadline; no retries, window search, or deadline extension.

    Contact candidate only freezes the C reference. It is not a contact pass.
    The first candidate locks a 2.5s settle plus 3s held assessment. The first
    free entry locks a 2.5s assessment. Failed/absent evidence terminates this
    cycle instead of selecting a later favourable interval. Release selection
    reuses the existing 23.5..25.9s dispatch window and three-axis motion proof.
    Independent capture must still prove motion at the *actual* first zero.
    """
    CONTACT_DEADLINE = 10.
    SETTLE = 2.5
    HELD = 3.
    FREE = 2.5
    RELEASE_EARLIEST = 23.5
    RELEASE_DEADLINE = 25.9
    END = 26.
    FRESH = .020

    def __init__(self, go):
        if not finite(go) or go < 0:
            raise ValueError("Finite nonnegative GO required")
        self.go = go
        self.last = go
        self.last_sample = None
        self.action = Action.SEEK
        self.window = None
        self.terminal = None

    def stop(self, reason):
        self.action = Action.STOP
        self.terminal = Decision(self.action, reason, self.window)
        return self.terminal

    @staticmethod
    def valid_proof(proof, window):
        return (type(proof) is IntervalProof and type(proof.passed) is bool
                and finite(proof.start) and finite(proof.end)
                and abs(proof.start - window[0]) <= 1e-9
                and abs(proof.end - window[1]) <= 1e-9)

    def advance(self, now, evidence):
        if self.terminal is not None:
            return self.terminal
        if not finite(now) or now < self.last:
            return self.stop("invalid_or_backward_clock")
        if now >= self.go + self.END:
            return self.stop("fixed_GO_deadline")
        if now - self.last >= self.FRESH:
            return self.stop("schedule_update_gap")
        if (type(evidence) is not Evidence or not finite(evidence.sample_time)
                or not self.go <= evidence.sample_time <= now
                or now - evidence.sample_time >= self.FRESH
                or (self.last_sample is not None
                    and evidence.sample_time < self.last_sample)
                or any(type(v) is not bool for v in
                       (evidence.contact_candidate, evidence.free_geometry,
                        evidence.motion_witness))):
            return self.stop("invalid_stale_or_reordered_evidence")
        self.last, self.last_sample = now, evidence.sample_time
        if ((evidence.held is not None and self.action != Action.HOLD)
                or (evidence.free is not None and self.action != Action.FREE)):
            return self.stop("proof_outside_its_stage")

        if self.action == Action.SEEK:
            if now >= self.go + self.CONTACT_DEADLINE:
                return self.stop("contact_not_acquired_before_deadline")
            if evidence.contact_candidate:
                self.window = (now + self.SETTLE, now + self.SETTLE + self.HELD)
                self.action = Action.HOLD
        elif self.action == Action.HOLD:
            if now >= self.window[1] + self.FRESH:
                return self.stop("held_evidence_missing_or_late")
            if evidence.held is not None:
                if now < self.window[1] or not self.valid_proof(evidence.held, self.window):
                    return self.stop("wrong_or_premature_held_window")
                if not evidence.held.passed:
                    return self.stop("first_held_window_failed")
                self.action, self.window = Action.WITHDRAW, None
        elif self.action == Action.WITHDRAW:
            if now + self.FREE >= self.go + self.RELEASE_DEADLINE:
                return self.stop("insufficient_time_for_free_window")
            if evidence.free_geometry:
                self.window = (now, now + self.FREE)
                self.action = Action.FREE
        elif self.action == Action.FREE:
            if not evidence.free_geometry:
                return self.stop("first_free_window_left_free_region")
            if now >= self.window[1] + self.FRESH:
                return self.stop("free_evidence_missing_or_late")
            if evidence.free is not None:
                if now < self.window[1] or not self.valid_proof(evidence.free, self.window):
                    return self.stop("wrong_or_premature_free_window")
                if not evidence.free.passed:
                    return self.stop("first_free_window_failed")
                self.action, self.window = Action.WAIT_MOTION, None
        elif self.action == Action.WAIT_MOTION:
            if not evidence.free_geometry:
                return self.stop("free_region_lost_before_release")
            if now >= self.go + self.RELEASE_DEADLINE:
                return self.stop("no_motion_witness_before_deadline")
            if now >= self.go + self.RELEASE_EARLIEST and evidence.motion_witness:
                self.action = Action.REMOVE_C
                self.terminal = Decision(self.action, "first_eligible_motion_witness")
                return self.terminal
        return Decision(self.action, "await_first_valid_evidence", self.window)
