#!/usr/bin/env python3
"""Read-only live PICO tracker and Tianji target-pose monitor.

This tool reads the XRoboToolkit SDK directly, applies the same incremental
mapping and One-Euro filters as pico_input, and displays the resulting arm
targets. It does not connect to or command a Tianji robot.
"""

from __future__ import annotations

import curses
import math
import socket
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
PICO_CONFIG = ROOT / "src/input_devices/pico_input/config/pico_input.yaml"
ROBOT_CONFIG = ROOT / "src/output_devices/tianji_world_output/config/tianji_robot.yaml"
PICO_PACKAGE = ROOT / "src/input_devices/pico_input"
TIANJI_PACKAGE = ROOT / "src/output_devices/tianji_world_output"
ROLES = ("left_wrist", "right_wrist", "left_arm", "right_arm")


def load_controller(config):
    """Load the production PICO incremental mapping from the source tree."""
    sys.path.insert(0, str(PICO_PACKAGE))
    sys.path.insert(0, str(TIANJI_PACKAGE))
    from pico_input.incremental_controller import IncrementalController
    from tianji_world_output.config_loader import TianjiConfig

    robot_config = TianjiConfig.load(str(ROBOT_CONFIG))
    controller = IncrementalController(
        config=robot_config,
        rate=float(config.get("publish_rate", 90.0)),
        min_cutoff=float(config.get("one_euro_min_cutoff", 1.0)),
        beta=float(config.get("one_euro_beta", 0.7)),
        elbow_min_cutoff=float(config.get("elbow_min_cutoff", 0.3)),
    )
    return controller, robot_config


def read_frame(sdk, serial_to_role):
    """Return valid poses indexed by role, plus the SDK frame timestamp."""
    count = max(0, int(sdk.num_motion_data_available()))
    serials = list(sdk.get_motion_tracker_serial_numbers() or [])
    poses = list(sdk.get_motion_tracker_pose() or [])
    result = {}
    for i in range(min(count, len(serials), len(poses))):
        role = serial_to_role.get(str(serials[i]))
        if role is None:
            continue
        pose = np.asarray(poses[i], dtype=float)
        if pose.shape != (7,) or not np.isfinite(pose).all():
            continue
        qnorm = np.linalg.norm(pose[3:])
        if qnorm < 0.95 or qnorm > 1.05:
            continue
        pose[3:] /= qnorm
        result[role] = pose
    return result, int(sdk.get_time_stamp_ns())


def fmt_vec(values, scale=1.0, precision=3):
    values = np.asarray(values, dtype=float) * scale
    return "[" + ", ".join(f"{v:+.{precision}f}" for v in values) + "]"


def tracker_delta(current, reference):
    delta_pos = np.asarray(current[:3]) - np.asarray(reference[:3])
    current_rot = Rotation.from_quat(current[3:])
    reference_rot = Rotation.from_quat(reference[3:])
    delta_rot = current_rot * reference_rot.inv()
    delta_euler = delta_rot.as_euler("xyz", degrees=True)
    return delta_pos, delta_euler


def rotation_delta_world(current, reference, controller):
    """Express the tracker orientation delta about common robot X/Y/Z axes."""
    current_rot = Rotation.from_quat(current[3:])
    reference_rot = Rotation.from_quat(reference[3:])
    delta_pico = current_rot * reference_rot.inv()
    delta_world = Rotation.from_matrix(
        controller.pico_to_robot @ delta_pico.as_matrix() @ controller.pico_to_robot.T
    )
    return delta_world.as_euler("xyz", degrees=True)


def chest_pose_to_world(position, orientation_quat, side, robot_config):
    """Convert a side-specific arm-base target into common robot/world axes."""
    rotation_world_to_chest = robot_config.get_world_to_chest_rotation(side)
    rotation_chest_to_world = rotation_world_to_chest.T
    translation_world_chest = robot_config.world_to_chest_trans[side]
    position_world = translation_world_chest + rotation_chest_to_world @ position
    rotation_chest = Rotation.from_quat(orientation_quat).as_matrix()
    rotation_world = rotation_chest_to_world @ rotation_chest
    orientation_world_xyz_deg = Rotation.from_matrix(rotation_world).as_euler("xyz", degrees=True)
    return position_world, orientation_world_xyz_deg


def make_lines(poses, timestamp, last_fresh, reference, output, serials,
               controller, robot_config):
    age = max(0.0, time.monotonic() - last_fresh) if last_fresh else math.inf
    status = "LIVE" if timestamp and age < 0.25 else "STALE / WAITING"
    lines = [
        "PICO tracker -> Tianji target pose monitor (read only)",
        f"Input: {status} | frame age: {age * 1000:.0f} ms | valid configured trackers: {len(poses)}/4",
        "R: record a new tracker reference pose     Q: quit",
        "",
        "Human-aligned axes: +X forward, +Y left, +Z up (assuming you face the robot). Initialization sets Δ=0.",
        "Absolute targets are in the common robot-base frame; per-arm IK receives its own arm-base pose.",
        "WRIST TRACKERS  (mounted on back of hand)",
    ]
    if reference is None:
        lines.append("Waiting for all four configured trackers to be valid; first complete frame becomes the reference.")
    else:
        for side in ("left", "right"):
            role = f"{side}_wrist"
            pose = poses.get(role)
            if pose is None:
                lines.append(f"{side:<5} waiting for {role}")
                continue
            dp, dr = tracker_delta(pose, reference[role])
            dp_world = controller.pico_to_robot @ dp
            target_pos, target_quat = output["wrist_targets"].get(side, (None, None))
            lines.append(f"{side.upper()} raw PICO pos m: {fmt_vec(pose[:3])} | raw Δ cm: {fmt_vec(dp, 100, 1)}")
            raw_euler = Rotation.from_quat(pose[3:]).as_euler("xyz", degrees=True)
            world_delta_rot = rotation_delta_world(pose, reference[role], controller)
            lines.append(f"       raw PICO quat: {fmt_vec(pose[3:], 1, 3)} | raw XYZ deg: {fmt_vec(raw_euler, 1, 1)}")
            lines.append(f"       Δ PICO XYZ deg: {fmt_vec(dr, 1, 1)} | Δ human axes XYZ deg: {fmt_vec(world_delta_rot, 1, 1)}")
            lines.append(f"       mapped Δ human axes m: {fmt_vec(dp_world)}")
            if target_pos is not None:
                target_world_pos, target_world_rot = chest_pose_to_world(
                    target_pos, target_quat, side, robot_config
                )
                init_world_pos, init_world_rot = chest_pose_to_world(
                    robot_config.init_pos[side], robot_config.init_quat[side],
                    side, robot_config,
                )
                target_delta_pos_cm = 100.0 * (target_world_pos - init_world_pos)
                target_delta_rot = (
                    Rotation.from_euler("xyz", target_world_rot, degrees=True)
                    * Rotation.from_euler("xyz", init_world_rot, degrees=True).inv()
                ).as_euler("xyz", degrees=True)
                lines.append(f"       target robot-base pos m: {fmt_vec(target_world_pos)} | XYZ deg {fmt_vec(target_world_rot, 1, 1)}")
                lines.append(f"       target Δ human axes cm: {fmt_vec(target_delta_pos_cm, 1, 1)} | Δ XYZ deg {fmt_vec(target_delta_rot, 1, 1)}")
            else:
                lines.append("       target pose unavailable")

    lines.extend([
        "",
        "UPPER-ARM TRACKERS  (outer upper arm; mapped position drives elbow direction)",
    ])
    if reference is not None:
        for side in ("left", "right"):
            role = f"{side}_arm"
            pose = poses.get(role)
            if pose is None:
                lines.append(f"{side:<5} waiting for {role}")
                continue
            dp, dr = tracker_delta(pose, reference[role])
            dp_world = controller.pico_to_robot @ dp
            lines.append(f"{side.upper()} raw PICO pos m: {fmt_vec(pose[:3])} | raw Δ cm: {fmt_vec(dp, 100, 1)}")
            lines.append(f"       raw PICO quat: {fmt_vec(pose[3:], 1, 3)}")
            lines.append(f"       Δ PICO XYZ deg: {fmt_vec(dr, 1, 1)} | Δ human axes XYZ deg: {fmt_vec(rotation_delta_world(pose, reference[role], controller), 1, 1)}")
            lines.append(f"       mapped Δ human axes m: {fmt_vec(dp_world)} | arm-base target m: {fmt_vec(output['arm_targets'].get(side, [np.nan] * 3))}")

    for side in ("left", "right"):
        ik_dir = output["elbow_directions"].get(side)
        if ik_dir is None:
            continue
        lines.append(f"      {side} IK elbow zsp direction: {fmt_vec(ik_dir, 1, 3)}")

    lines.extend([
        "",
        "Target = configured Tianji init pose + tracker delta (same mapping/filter as pico_input).",
        "Angles are XYZ Euler display values (degrees); tracker deltas are relative to the displayed initialization reference.",
        "Axes follow the configured PICO->robot transform; human-axis alignment assumes you face the robot.",
        "A human-centered absolute origin is not calibrated; use target Δ human axes for action-direction diagnosis.",
        "This view shows target poses, not measured robot feedback. No robot SDK or control topic is used.",
        "Configured tracker SNs: " + ", ".join(f"{role}={serials[role]}" for role in ROLES),
    ])
    return lines


def monitor(screen, sdk, serials, controller, robot_config):
    curses.curs_set(0)
    screen.nodelay(True)
    screen.timeout(0)
    serial_to_role = {serials[role]: role for role in ROLES}
    reference = None
    last_frame = None
    last_fresh = None
    poses = {}
    latest_timestamp = 0
    output = {"wrist_targets": {}, "arm_targets": {}, "elbow_directions": {}}
    while True:
        key = screen.getch()
        if key in (ord("q"), ord("Q"), 27):
            return
        if key in (ord("r"), ord("R")) and len(poses) == 4:
            controller.reset()
            controller.initialize({f"pico_{role}": poses[role] for role in ROLES})
            reference = {role: pose.copy() for role, pose in poses.items()}

        current, frame = read_frame(sdk, serial_to_role)
        if frame and frame != last_frame:
            last_frame = frame
            latest_timestamp = frame
            last_fresh = time.monotonic()
            poses = current
            if len(poses) == 4 and reference is None:
                reference = {role: pose.copy() for role, pose in poses.items()}
                controller.initialize({f"pico_{role}": poses[role] for role in ROLES})
            output = {"wrist_targets": {}, "arm_targets": {}, "elbow_directions": {}}
            if reference is not None:
                for side in ("left", "right"):
                    wrist_role = f"{side}_wrist"
                    arm_role = f"{side}_arm"
                    if wrist_role in poses and wrist_role in reference:
                        wrist_target = controller.compute_target_pose(
                            poses[wrist_role], f"pico_{wrist_role}"
                        )
                        if wrist_target[0] is not None:
                            output["wrist_targets"][side] = wrist_target
                    if arm_role in poses and arm_role in reference:
                        arm_target = controller.compute_target_pose(
                            poses[arm_role], f"pico_{arm_role}"
                        )
                        if arm_target[0] is not None:
                            output["arm_targets"][side] = arm_target[0]
                for side in ("left", "right"):
                    wrist_pos = output["wrist_targets"].get(side, (None, None))[0]
                    arm_pos = output["arm_targets"].get(side)
                    if wrist_pos is None or arm_pos is None:
                        continue
                    physical_dir, _ = controller.compute_elbow_direction(
                        np.zeros(3), wrist_pos, arm_pos, side
                    )
                    output["elbow_directions"][side] = -physical_dir
        elif current:
            # Keep the last good full frame visible through brief SDK frame gaps.
            poses = current

        lines = make_lines(poses, latest_timestamp, last_fresh, reference,
                           output, serials, controller, robot_config)
        screen.erase()
        height, width = screen.getmaxyx()
        if width < 100 or height < 30:
            lines = ["Enlarge the terminal to at least 100 columns x 30 rows.", "Q: quit"]
        for row, line in enumerate(lines[:height]):
            try:
                screen.addnstr(row, 0, line, max(0, width - 1))
            except curses.error:
                pass
        screen.refresh()
        time.sleep(0.01)


def main():
    if not PICO_CONFIG.is_file():
        raise FileNotFoundError(f"Missing tracker configuration: {PICO_CONFIG}")
    raw = yaml.safe_load(PICO_CONFIG.read_text()) or {}
    config = raw.get("pico_input_node", {}).get("ros__parameters", {})
    serials = {role: str(config.get(f"tracker_sn_{role}", "")).strip() for role in ROLES}
    missing = [role for role, serial in serials.items()
               if not serial or serial.startswith("YOUR_")]
    if missing or len(set(serials.values())) != len(ROLES):
        raise ValueError(
            "Fill four unique tracker SNs in pico_input.yaml; invalid roles: "
            + ", ".join(missing or ROLES)
        )
    try:
        with socket.create_connection(("127.0.0.1", 60061), timeout=2):
            pass
    except OSError as exc:
        raise RuntimeError(
            "PC Service is not listening on 127.0.0.1:60061. Start tools/pico_uv.sh service first."
        ) from exc

    import xrobotoolkit_sdk as sdk

    sdk.init()
    controller, robot_config = load_controller(config)
    try:
        curses.wrapper(monitor, sdk, serials, controller, robot_config)
    finally:
        sdk.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"pico_pose_monitor: {exc}", file=sys.stderr)
        raise
