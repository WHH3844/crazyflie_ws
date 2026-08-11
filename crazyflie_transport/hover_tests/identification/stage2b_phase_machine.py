"""Pure Stage 2B phase transition guard used by tests and future execution."""

from __future__ import annotations

from dataclasses import dataclass


STAGE2B_PHASE_ORDER = (
    "PRE_TAKEOFF",
    "TAKEOFF",
    "PRE_FULLSTATE_HOVER",
    "FULLSTATE_WARMUP",
    "PROFILE_HOLD_BEFORE",
    "PROFILE_RAMP_UP",
    "PROFILE_CONSTANT",
    "PROFILE_RAMP_DOWN",
    "PROFILE_HOLD_AFTER",
    "RECOVERY_HOLD",
    "LOW_LEVEL_DESCENT",
    "TOUCHDOWN_VERIFY",
    "STOP_DISARM",
    "GROUND_VERIFY",
    "PRIORITY_CLEANUP",
    "FINISHED",
)
TERMINAL_PHASES = ("FINISHED", "ABORTED")


@dataclass
class Stage2BPhaseMachine:
    phase: str = "PRE_TAKEOFF"

    def transition(self, target: str) -> str:
        if target not in STAGE2B_PHASE_ORDER and target != "ABORTED":
            raise ValueError(f"Unknown Stage 2B phase: {target}")
        if self.phase in TERMINAL_PHASES:
            raise RuntimeError(f"Cannot leave terminal phase {self.phase}")
        if target == "ABORTED":
            self.phase = target
            return self.phase
        current_index = STAGE2B_PHASE_ORDER.index(self.phase)
        expected_index = current_index + 1
        if expected_index >= len(STAGE2B_PHASE_ORDER):
            raise RuntimeError(f"No transition is available after {self.phase}")
        expected = STAGE2B_PHASE_ORDER[expected_index]
        if target != expected:
            raise RuntimeError(
                f"Invalid Stage 2B transition {self.phase} -> {target}; expected {expected}"
            )
        self.phase = target
        return self.phase
