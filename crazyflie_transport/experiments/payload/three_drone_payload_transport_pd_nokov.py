#!/usr/bin/env python3
"""Run one self-checked, payload-feedback three-Crazyflie transport trial."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from payload_transport.mission import PayloadTransportMission  # noqa: E402


def parse_args():
    parser = argparse.ArgumentParser(
        description="三机吊载传统 PD 闭环运输；自动检查完成后只需输入一次 FLY。"
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=ROOT / "config" / "payload_pd_transport.yaml",
    )
    parser.add_argument("--experiment-id", default=None)
    parser.add_argument("--trial-id", default=None)
    parser.add_argument("--output-root", type=Path, default=None)
    parser.add_argument("--height", type=float, default=None)
    parser.add_argument("--distance", type=float, default=None)
    parser.add_argument("--transport-duration", type=float, default=None)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    mission = PayloadTransportMission(
        args.config,
        experiment_id=args.experiment_id,
        trial_id=args.trial_id,
        output_root=args.output_root,
        height=args.height,
        distance=args.distance,
        transport_duration=args.transport_duration,
    )
    mission.run()


if __name__ == "__main__":
    main()

