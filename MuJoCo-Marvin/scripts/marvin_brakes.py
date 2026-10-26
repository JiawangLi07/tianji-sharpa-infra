#!/usr/bin/env python3
"""Standalone Tianji/Marvin brake release/hold — no ROS, no teleop session.

Marvin accepts a single TCP session, so this tool connects, acts, and
disconnects immediately. Typical flow:

    # 1. Arm powered, E-stop ready, workspace clear — then release brakes
    python scripts/marvin_brakes.py release --robot-ip 192.168.1.190

    # 2. Start teleop (it opens its own session, ramps to home, servos)

    # 3. Teleop exit drives the controller to state 0 (brakes engage) and
    #    releases the session; use this only if you need to re-hold manually:
    python scripts/marvin_brakes.py hold --robot-ip 192.168.1.190

NEVER run this while teleop (or the Monitor brake UI) is connected —
the second TCP session will be refused or will tear down the first one.
"""

import argparse
import time

from mujoco_marvin.tianji_backend import load_sdk


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=("release", "hold"))
    parser.add_argument("--robot-ip", required=True, help="Tianji controller cabinet IP")
    parser.add_argument("--sdk-dir", default=None,
                        help="SDK dir (fx_robot.py + lib/); default MARVIN_SDK_DIR or ./vendor")
    args = parser.parse_args()

    Robot, _ = load_sdk(args.sdk_dir)
    robot = Robot()
    robot.connect(args.robot_ip)
    time.sleep(0.5)
    value = 2 if args.action == "release" else 1
    for arm, param in (("left", "BRAK0"), ("right", "BRAK1")):
        robot.set_param("int", param, value)
        print(f"{arm} arm brake -> {args.action} ({param}={value})", flush=True)
    time.sleep(0.3)
    robot.release_robot()
    print("TCP session released; safe to start teleop.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
