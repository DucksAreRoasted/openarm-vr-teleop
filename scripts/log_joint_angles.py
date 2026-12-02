"""Read-only joint angle logger for passive stop capture.

Sends only state queries (0xCC); never enables a drive or writes a parameter.
The operator moves a de-energized, supported arm to each hard stop and holds
it long enough for the plateau to be visible in the CSV.
"""
import argparse
from datetime import datetime, timezone
import math
import socket
import sys
import time
from pathlib import Path

import yaml  # noqa: F401  (capture_joint_stops imports it too)

from capture_joint_stops import Encoder


def angle(encoder):
    payload = encoder.query(0xcc)
    raw = int.from_bytes(payload[1:3], "big")
    return math.degrees((2 * raw / 65535 - 1) * encoder.scale)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("side", choices=("right", "left"))
    parser.add_argument("--duration", type=float, default=900.0)
    parser.add_argument("--rate", type=float, default=5.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not (0 < args.rate <= 10):
        parser.error("rate must be in (0, 10] Hz")
    interface = "can0" if args.side == "right" else "can1"
    stamp = datetime.now(timezone.utc)
    output = args.output or (Path(__file__).resolve().parents[1] / "recordings/joint_stops"
                             / f"passive-{args.side}-{stamp.strftime('%Y%m%dT%H%M%S%fZ')}.csv")
    output.parent.mkdir(parents=True, exist_ok=True)
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.bind((interface,))
        encoders = [Encoder(bus, joint) for joint in range(1, 8)]
        # Refuse to run against an energized arm.
        for joint, encoder in enumerate(encoders, 1):
            if encoder.query(0xcc)[0] >> 4:
                raise ValueError(f"{interface} J{joint} 已使能，拒绝被动记录")
        deadline = time.monotonic() + args.duration
        with output.open("w") as stream:
            stream.write("time_iso,J1,J2,J3,J4,J5,J6,J7\n")
            stream.flush()
            print(f"recording {interface} -> {output}", flush=True)
            while time.monotonic() < deadline:
                now = time.monotonic()
                values = [angle(encoder) for encoder in encoders]
                line = datetime.now(timezone.utc).isoformat() + "," + ",".join(
                    f"{value:.4f}" for value in values)
                stream.write(line + "\n")
                stream.flush()
                time.sleep(max(0.0, 1.0 / args.rate - (time.monotonic() - now)))
    print(f"saved {output}", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, OSError, EOFError, KeyboardInterrupt) as exc:
        sys.exit(f"记录已停止：{exc}")
