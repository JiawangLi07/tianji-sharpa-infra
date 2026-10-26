"""Tracker acquisition and calibrated axes shared by every teleop backend."""

import json
from pathlib import Path
import time

import numpy as np

from robot_description import ROBOT_TO_MODEL

ROLES = ("left_wrist", "right_wrist", "left_arm", "right_arm")
# Operator X-forward/Y-left/Z-up mapped to the full assembly's URDF world.
ROBOT_TO_SIM = ROBOT_TO_MODEL
DEFAULT_ALIGNMENT = Path(__file__).resolve().parents[2] / ".local/pico-axis-calibration.json"


class TrackerActivity:
    """Report position and orientation activity separately from packet arrival.

    Rotation can keep updating while the source repeats its last position.
    Neither a new packet nor a changed quaternion proves live XYZ tracking.
    These are activity observations, not an SDK tracking-validity flag.
    """

    def __init__(self, serials):
        self.serials = dict(serials)
        self.last_frame = None
        self.samples = {}

    def observe(self, poses, frame, now=None):
        if not frame or frame == self.last_frame:
            return
        now = time.monotonic() if now is None else now
        self.last_frame = frame
        for role, serial in self.serials.items():
            pose = poses.get(serial)
            if pose is None:
                continue
            pose = np.asarray(pose, dtype=float)
            if pose.shape != (7,) or not np.isfinite(pose).all():
                continue
            norm = np.linalg.norm(pose[3:])
            if not .95 <= norm <= 1.05:
                continue
            pose = pose.copy()
            pose[3:] /= norm
            previous = self.samples.get(role)
            # Compare against the last moving anchor so gradual real motion
            # accumulates. Ignore sub-0.1 mm float noise and quaternion signs.
            position_changed = (previous is None or
                                np.linalg.norm(pose[:3] - previous["position_anchor"]) > .0001)
            rotation_changed = (previous is None or
                                abs(np.dot(pose[3:], previous["rotation_anchor"])) <
                                np.cos(np.deg2rad(.1) / 2.))
            self.samples[role] = {
                "pose": pose.copy(), "seen_at": now,
                "position_anchor": pose[:3].copy() if position_changed else previous["position_anchor"],
                "rotation_anchor": pose[3:].copy() if rotation_changed else previous["rotation_anchor"],
                "position_changed_at": now if position_changed else previous["position_changed_at"],
                "rotation_changed_at": now if rotation_changed else previous["rotation_changed_at"],
            }

    def component_status(self, role, component, now=None):
        if component not in ("position", "rotation"):
            raise ValueError("component must be position or rotation")
        now = time.monotonic() if now is None else now
        sample = self.samples.get(role)
        if sample is None:
            return "NO DATA", None
        if now - sample["seen_at"] > .25:
            return "NO FRESH PACKETS", now - sample["seen_at"]
        age = max(0., now - sample[f"{component}_changed_at"])
        return ("UNCHANGED" if age >= 2. else "UPDATING"), age

    def status(self, role, now=None):
        position, age = self.component_status(role, "position", now)
        rotation, rotation_age = self.component_status(role, "rotation", now)
        if position == "UNCHANGED" and rotation == "UPDATING":
            return "XYZ UNCHANGED / ROT UPDATING", age
        if position == rotation == "UNCHANGED":
            return "UNCHANGED", min(age, rotation_age)
        return position, age

    def diagnostic_lines(self, now=None):
        now = time.monotonic() if now is None else now
        lines = []
        for role, serial in self.serials.items():
            components = []
            for label, component in (("XYZ", "position"), ("ROT", "rotation")):
                state, age = self.component_status(role, component, now)
                suffix = f" {age:.1f}s" if age is not None and state != "UPDATING" else ""
                components.append(f"{label}: {state}{suffix}")
            lines.append(f"{role} [{serial[-5:]}]: " + " | ".join(components))
        if any(self.component_status(role, "position", now)[0] == "UNCHANGED" for role in self.serials):
            lines.append("XYZ UNCHANGED: stationary or position tracking held. Rotation alone does not prove live XYZ.")
        return lines


def rotation_matrix(value):
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or not np.allclose(matrix @ matrix.T, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(matrix), 1., atol=1e-6)):
        raise ValueError("Expected a finite right-handed 3x3 rotation matrix")
    return matrix


def fit_alignment(displacements):
    """Fit measured forward/left/up strokes to operator X/Y/Z, preserving scale.

    Each row is a displacement measured in the SDK tracking frame. Reject
    parallel, tiny or reflected strokes instead of guessing another yaw.
    """
    strokes = np.asarray(displacements, dtype=float)
    if strokes.shape != (3, 3) or not np.isfinite(strokes).all():
        raise ValueError("Need three finite forward/left/up displacements")
    lengths = np.linalg.norm(strokes, axis=1)
    if np.any(lengths < 0.08):
        raise ValueError("每个方向请移动至少 8 cm，再采集。")
    axes = strokes / lengths[:, None]
    if np.max(np.abs(axes @ axes.T - np.eye(3))) > 0.5:
        raise ValueError("三个动作方向没有明显分开，请从同一零点分别向前、向左、向上移动。")
    if np.linalg.det(axes) <= 0:
        raise ValueError("动作方向包含反向：请确认向左是你自己的左侧，向上是朝天花板。")
    u, _, vt = np.linalg.svd(axes)
    transform = rotation_matrix(u @ vt)
    mapped = (transform @ axes.T).T
    errors = np.degrees(np.arccos(np.clip(np.diag(mapped), -1., 1.)))
    if np.max(errors) > 15.:
        raise ValueError("动作偏离直线过多，请重新采集三个方向。")
    return transform, errors


def save_alignment(path, matrix, serials, strokes, errors):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    record = {
        "version": 1, "axes": "X forward, Y left, Z up (operator at calibration)",
        "tracker_to_robot": rotation_matrix(matrix).tolist(),
        "tracker_serials": dict(serials),
        "measured_strokes": np.asarray(strokes).tolist(),
        "fit_error_degrees": np.asarray(errors).tolist(),
    }
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


def load_alignment(path, serials):
    record = json.loads(Path(path).read_text(encoding="utf-8"))
    if record.get("version") != 1 or record.get("tracker_serials") != dict(serials):
        raise ValueError("Tracker 配置已变化，请重新标定方向。")
    return rotation_matrix(record["tracker_to_robot"])


def tracker_timestamp(sdk):
    """Prefer an available Motion timestamp, including SDKs exposing a zero stub."""
    motion_getter = getattr(sdk, "get_motion_timestamp_ns", None)
    motion_stamp = int(motion_getter()) if motion_getter is not None else 0
    if motion_stamp > 0:
        return "motion", motion_stamp
    return "overall", int(sdk.get_time_stamp_ns())


def read_tracker_frame(sdk):
    """Bracket separate SDK getters with the best available timestamp.

    Some app versions stream valid Motion poses without Motion.timeStampNs:
    the SDK getter exists but always returns zero. Use the overall timestamp
    in that case. That fallback measures packet freshness, not per-tracker
    freshness. A nonzero but stopped Motion timestamp must NOT fall back.
    """
    for _ in range(3):
        before = tracker_timestamp(sdk)
        serials = list(sdk.get_motion_tracker_serial_numbers())
        poses = list(sdk.get_motion_tracker_pose())
        count = int(sdk.num_motion_data_available())
        after = tracker_timestamp(sdk)
        if before != after:
            continue
        result = {}
        for i in range(min(max(count, 0), len(serials), len(poses))):
            pose = np.array(poses[i], dtype=float, copy=True)
            if pose.shape != (7,) or not np.isfinite(pose).all():
                continue
            norm = np.linalg.norm(pose[3:])
            if not 0.95 <= norm <= 1.05:
                continue
            pose[3:] /= norm
            result[str(serials[i])] = pose
        return result, after[1]
    return {}, 0
