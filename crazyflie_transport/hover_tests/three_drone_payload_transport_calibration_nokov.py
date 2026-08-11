#!/usr/bin/env python3

"""Compatibility entry for the categorized payload calibration program."""

from pathlib import Path
import sys


CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parent.parent
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.calibration.three_drone_payload_transport_calibration_nokov import (
    main,
)


if __name__ == "__main__":
    main()
