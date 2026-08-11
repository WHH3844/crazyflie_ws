import sys
from pathlib import Path

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.identification.stage2b_phase_machine import (
    STAGE2B_PHASE_ORDER,
    Stage2BPhaseMachine,
)


def test_stage2b_nominal_phase_order():
    machine = Stage2BPhaseMachine()
    for phase in STAGE2B_PHASE_ORDER[1:]:
        assert machine.transition(phase) == phase
    with pytest.raises(RuntimeError, match="terminal"):
        machine.transition("ABORTED")


def test_stage2b_rejects_skip_and_allows_abort():
    machine = Stage2BPhaseMachine()
    with pytest.raises(RuntimeError, match="expected TAKEOFF"):
        machine.transition("PROFILE_RAMP_UP")
    assert machine.transition("ABORTED") == "ABORTED"
    with pytest.raises(RuntimeError, match="terminal"):
        machine.transition("TAKEOFF")


def test_stage2b_rejects_unknown_phase():
    with pytest.raises(ValueError, match="Unknown"):
        Stage2BPhaseMachine().transition("FLY_NOW")
