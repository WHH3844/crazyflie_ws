#!/usr/bin/env python3
"""Entry point for Stage 2B no-arm logging isolation."""

from pathlib import Path
import sys


CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parent.parent
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.identification.disarmed_log_stability_ros import main


if __name__ == "__main__":
    raise SystemExit(main())
