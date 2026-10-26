#!/usr/bin/env python3
"""Read-only Tianji/Marvin connection smoke test — never moves the arms.

Connects, verifies telemetry is streaming (frame serial advances), prints
both arms' joint feedback and controller states, then releases the TCP
session. Sends nothing: no clear_error, no mode switch, no set_param.

Usage:
    python scripts/marvin_smoke.py --robot-ip 192.168.1.190
"""

import argparse
import time

import numpy as np

from mujoco_marvin.tianji_backend import load_sdk

STATE_NAMES = {0: "standby/braked", 1: "position", 3: "joint impedance"}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot-ip", required=True)
    parser.add_argument("--sdk-dir", default=None)
    args = parser.parse_args()

    Robot, DCSS = load_sdk(args.sdk_dir)
    robot = Robot()
    robot.connect(args.robot_ip)
    time.sleep(0.5)

    serials = set()
    samples = []
    for _ in range(10):
        sub = robot.subscribe(DCSS())
        out = sub["outputs"]
        serials.add(out[0]["frame_serial"])
        samples.append((sub["states"][0]["cur_state"], sub["states"][1]["cur_state"],
                        out[0]["fb_joint_pos"], out[1]["fb_joint_pos"]))
        time.sleep(0.1)

    a_state, b_state, left, right = samples[-1]
    print(f"telemetry: {len(serials) > 1} ({len(serials)} distinct frame serials over 1s)")
    print(f"left  arm state={a_state} ({STATE_NAMES.get(a_state, '?')})")
    print(f"right arm state={b_state} ({STATE_NAMES.get(b_state, '?')})")
    print(f"left  joints (deg): {np.round(left, 2).tolist()}")
    print(f"right joints (deg): {np.round(right, 2).tolist()}")

    robot.release_robot()
    print("TCP session released.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
