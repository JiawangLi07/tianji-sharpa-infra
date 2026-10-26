"""Chest-relative Full Body mapping, independent of IK and output backend."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from robot_description import ROOT
from tracking import ROBOT_TO_SIM


DEFAULT_CONFIG = ROOT / "src/input_devices/pico_input/config/pico_body.yaml"


def load_body_config(path=DEFAULT_CONFIG):
    config = yaml.safe_load(Path(path).read_text())
    if not isinstance(config, dict):
        raise ValueError("Body config must be a YAML mapping")
    for key in ("scale", "yaw_filter_seconds", "freshness_seconds", "prediction_seconds",
                "max_joint_speed_deg_s", "reset_speed_deg_s", "control_hz", "max_dt_seconds",
                "position_jump_m", "max_hand_speed_m_s", "rotation_jump_degrees",
                "max_hand_angular_speed_deg_s", "bone_length_change_fraction", "max_body_yaw_step_deg"):
        if key not in config or not math.isfinite(float(config[key])) or float(config[key]) <= 0:
            raise ValueError(f"{key} must be positive and finite")
        config[key] = float(config[key])
    up = np.asarray(config["raw_up_axis"], dtype=float)
    if up.shape != (3,) or not np.isfinite(up).all() or np.linalg.norm(up) < 1e-6:
        raise ValueError("raw_up_axis must be a finite nonzero 3-vector")
    config["raw_up_axis"] = (up / np.linalg.norm(up)).tolist()
    if config["reference_frame"] not in ("torso_yaw", "fixed_yaw"):
        raise ValueError("reference_frame must be torso_yaw or fixed_yaw")
    if config["orientation_joint"] not in ("wrist", "hand"):
        raise ValueError("orientation_joint must be wrist or hand")
    if config.get("hardware_requires_explicit_quality") is not True:
        raise ValueError("Hardware Body input requires explicit quality; UNKNOWN is simulation-only")
    if config["max_dt_seconds"] > .04:
        raise ValueError("max_dt_seconds must not exceed the shared core's 0.04 second cap")
    if config["bone_length_change_fraction"] >= 1.:
        raise ValueError("bone_length_change_fraction must be less than 1")
    return config


@dataclass
class BodyObservation:
    origin: np.ndarray
    body_to_raw: np.ndarray
    positions: dict
    rotations: dict
    lengths: dict
    received_at: float


class BodyRetarget:
    def __init__(self, config):
        self.config = config
        self.up = np.asarray(config["raw_up_axis"], dtype=float)
        self.reference = None
        self.baseline = None
        self.previous = None
        self.previous_raw_heading = None

    def reset(self):
        self.reference = None
        self.baseline = None
        self.previous = None
        self.previous_raw_heading = None

    def observe(self, frame):
        if not frame.complete:
            raise ValueError(frame.error or f"Need 24 valid Body nodes; got {int(frame.valid.sum())}")
        points = frame.poses[:, :3]
        shoulder_delta = points[16] - points[17]
        shoulder_width = np.linalg.norm(shoulder_delta)
        left = shoulder_delta - np.dot(shoulder_delta, self.up) * self.up
        if not .12 <= shoulder_width <= .8 or np.linalg.norm(left) < .10:
            raise ValueError("Shoulder frame is degenerate or shoulder width is invalid")
        left /= np.linalg.norm(left)
        body_to_raw = np.column_stack((np.cross(left, self.up), left, self.up))
        raw_heading = body_to_raw.copy()
        origin = .5 * (points[16] + points[17])
        previous = self.previous
        if previous is not None:
            difference = Rotation.from_matrix(body_to_raw @ previous.body_to_raw.T)
            angle = Rotation.from_matrix(body_to_raw @ self.previous_raw_heading.T).magnitude()
            if np.degrees(angle) > self.config["max_body_yaw_step_deg"]:
                raise ValueError("Body heading jumped; re-record the reference")
            dt = max(0., frame.received_at - previous.received_at)
            if self.config["reference_frame"] == "fixed_yaw":
                body_to_raw = previous.body_to_raw.copy()
            else:
                alpha = 1. - math.exp(-dt / self.config["yaw_filter_seconds"])
                body_to_raw = Rotation.from_rotvec(alpha * difference.as_rotvec()).as_matrix() @ previous.body_to_raw
        positions = {}
        rotations = {}
        lengths = {}
        for side, ids in (("left", (16, 18, 20, 22)), ("right", (17, 19, 21, 23))):
            shoulder, elbow, wrist, hand = ids
            for role, index in zip(("shoulder", "elbow", "wrist", "hand"), ids):
                positions[f"{side}_{role}"] = body_to_raw.T @ (points[index] - origin)
            index = wrist if self.config["orientation_joint"] == "wrist" else hand
            rotations[side] = Rotation.from_matrix(body_to_raw.T) * Rotation.from_quat(frame.poses[index, 3:])
            lengths[side] = np.array([np.linalg.norm(points[elbow] - points[shoulder]),
                                      np.linalg.norm(points[wrist] - points[elbow])])
            if np.any(lengths[side] < .08) or np.any(lengths[side] > .65):
                raise ValueError(f"{side} arm has implausible segment lengths")
        observation = BodyObservation(origin, body_to_raw, positions, rotations, lengths, frame.received_at)
        if previous is not None:
            dt = max(0., frame.received_at - previous.received_at)
            for side in ("left", "right"):
                dp = np.linalg.norm(positions[f"{side}_wrist"] - previous.positions[f"{side}_wrist"])
                dr = np.degrees((rotations[side] * previous.rotations[side].inv()).magnitude())
                if dp > self.config["position_jump_m"] + self.config["max_hand_speed_m_s"] * dt:
                    raise ValueError(f"{side} wrist position jumped")
                if dr > self.config["rotation_jump_degrees"] + self.config["max_hand_angular_speed_deg_s"] * dt:
                    raise ValueError(f"{side} wrist rotation jumped")
                if self.reference is not None:
                    ratio = np.abs(lengths[side] / self.reference.lengths[side] - 1.)
                    if np.any(ratio > self.config["bone_length_change_fraction"]):
                        raise ValueError(f"{side} reconstructed bone length changed")
        self.previous = observation
        self.previous_raw_heading = raw_heading
        return observation

    def capture(self, observation, controller, save_path=None):
        controller.capture_baseline()
        self.reference = observation
        self.baseline = controller.baseline
        if save_path is not None:
            record = {
                "version": 1, "source": "pico_body", "config": self.config,
                "origin_raw": observation.origin.tolist(),
                "body_to_raw": observation.body_to_raw.tolist(),
                "positions_body_m": {k: v.tolist() for k, v in observation.positions.items()},
                "rotations_body_xyzw": {k: v.as_quat().tolist() for k, v in observation.rotations.items()},
                "arm_lengths_m": {k: v.tolist() for k, v in observation.lengths.items()},
                "robot_reference_rad": controller.arm_command().tolist(),
                "note": "Session reference only; always capture fresh after startup/recovery",
            }
            path = Path(save_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix(path.suffix + ".tmp")
            temporary.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
            temporary.replace(path)

    def targets(self, observation):
        if self.reference is None:
            raise RuntimeError("Body reference has not been recorded")
        result = {}
        transform = Rotation.from_matrix(ROBOT_TO_SIM)
        for side in ("left", "right"):
            delta = observation.positions[f"{side}_wrist"] - self.reference.positions[f"{side}_wrist"]
            elbow_delta = observation.positions[f"{side}_elbow"] - self.reference.positions[f"{side}_elbow"]
            turn = observation.rotations[side] * self.reference.rotations[side].inv()
            position, rotation = self.baseline[side]["tcp"]
            elbow, _ = self.baseline[side]["elbow"]
            result[side] = (
                position + self.config["scale"] * ROBOT_TO_SIM @ delta,
                transform * turn * transform.inv() * rotation,
                elbow + self.config["scale"] * ROBOT_TO_SIM @ elbow_delta,
            )
        return result
