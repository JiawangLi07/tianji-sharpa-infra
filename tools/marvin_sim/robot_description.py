"""Shared arm description and home pose for simulated and hardware output."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


ROOT = Path(__file__).resolve().parents[2]
MODEL_DIR = ROOT / "Marvin/marvin_dual_arm"
MODEL_URDF = MODEL_DIR / "urdf/marvin_dual_arm.urdf"
ROBOT_CONFIG = ROOT / "src/output_devices/tianji_world_output/config/tianji_robot.yaml"
SIDES = ("left", "right")


def load_home_joints(config_path=ROBOT_CONFIG, profile="default"):
    raw = yaml.safe_load(Path(config_path).read_text())
    values = raw["init_joints"] if profile == "default" else raw["home_profiles"][profile]
    result = {}
    for side in SIDES:
        joints = np.asarray(values[side], dtype=float)
        if joints.shape != (7,) or not np.isfinite(joints).all():
            raise ValueError(f"{side} init_joints must contain seven finite angles in degrees")
        result[side] = joints.tolist()
    return result


def home_profile_names(config_path=ROBOT_CONFIG):
    raw = yaml.safe_load(Path(config_path).read_text())
    return ["default", *raw.get("home_profiles", {})]


def load_hand_mounts(config_path=ROBOT_CONFIG):
    """Fixed TCP-to-hand rotations; never refit them when home joints change."""
    raw = yaml.safe_load(Path(config_path).read_text())
    result = {}
    for side in SIDES:
        quat = np.asarray(raw["hand_mount_quat_wxyz"][side], dtype=float)
        if quat.shape != (4,) or not np.isfinite(quat).all() or abs(np.linalg.norm(quat) - 1.) > 1e-5:
            raise ValueError(f"{side} hand mount must be a unit quaternion [w,x,y,z]")
        result[side] = quat / np.linalg.norm(quat)
    return result


def robot_frame_in_model():
    """Get forward/left/up from the URDF's fixed arm-base placement.

    The URDF world is kept intact, including the stand and mount transforms.
    Tracker calibration maps to operator axes first; this fixed model rotation
    then carries those axes into the new assembly. No room yaw is guessed.
    """
    root = ET.parse(MODEL_URDF).getroot()
    children = {}
    for joint in root.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    poses = {"world": np.eye(4)}

    def visit(parent):
        for joint in children.get(parent, []):
            if joint.get("type") != "fixed":
                continue
            origin = joint.find("origin")
            transform = np.eye(4)
            if origin is not None:
                transform[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
                transform[:3, :3] = Rotation.from_euler(
                    "xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")).as_matrix()
            child = joint.find("child").get("link")
            poses[child] = poses[parent] @ transform
            visit(child)

    visit("world")
    left = poses["Base_L"][:3, 3] - poses["Base_R"][:3, 3]
    up = np.array([0., 0., 1.])
    left -= np.dot(left, up) * up
    if np.linalg.norm(left) < 1e-6:
        raise ValueError("URDF must place left and right bases apart horizontally")
    left /= np.linalg.norm(left)
    forward = np.cross(left, up)
    return np.column_stack([forward, left, up])


ROBOT_TO_MODEL = robot_frame_in_model()
