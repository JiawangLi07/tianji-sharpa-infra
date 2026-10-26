#!/usr/bin/env python3
"""PICO Motion Trackers -> dual Marvin M6 arms (simulated and/or real).

Unified teleop: one mapping core (record tracker and robot poses together,
apply tracker pose deltas, guide the elbow in the wrist task's null space,
solve IK against the Marvin URDF in MuJoCo) streams 7 joint angles per arm
to switchable output backends:

- ``sim``:   MuJoCo viewer / headless kinematic rendering (default)
- ``robot``: real arms via the Tianji SDK joint-position stream
             (tianji_backend.TianjiJointBackend)
- ``both``:  viewer and real arms together

The real-robot backend reuses the same standing-pose keyframe as the sim, so
the operator reference posture is identical on both targets.
"""

import argparse
import math
from queue import SimpleQueue
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from tracking import (
    DEFAULT_ALIGNMENT, ROBOT_TO_SIM, ROLES, TrackerActivity, load_alignment,
    read_tracker_frame, rotation_matrix,
)
from ik import wrist_and_elbow_steps
from robot_description import (
    MODEL_DIR, MODEL_URDF, ROBOT_CONFIG, ROOT,
    home_profile_names, load_hand_mounts, load_home_joints,
)

TRACKER_CONFIG = ROOT / "src/input_devices/pico_input/config/pico_input.yaml"
# Wuji Hand description (cloned wujihandros2 submodule). The hand is attached
# to each arm TCP as a passive visual reference — no joint data drives it.
HAND_DESCRIPTION = ROOT / "src/wujihandros2/external/wuji-description/hand/body"
HAND_URDF = {side: HAND_DESCRIPTION / "urdf" / f"{side}-ros.urdf" for side in ("left", "right")}
HAND_MESH_DIR = HAND_DESCRIPTION / "meshes"
HAND_PACKAGE_PREFIX = "package://wuji_description/meshes/"
HAND_RGBA = "0.9 0.82 0.75 1"

# This exact configuration is used by both the model keyframe and real-arm
# startup ramp. Values are degrees in URDF / SDK joint order, Joint1..Joint7.
HOME_JOINTS_DEG = load_home_joints()


def floats(value):
    return np.fromstring(value, sep=" ")


def origin(parent):
    item = parent.find("origin")
    if item is None:
        return np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    xyz = floats(item.get("xyz", "0 0 0"))
    quat_xyzw = Rotation.from_euler("xyz", floats(item.get("rpy", "0 0 0"))).as_quat()
    return xyz, quat_xyzw[[3, 0, 1, 2]]


def vec(values):
    return " ".join(f"{float(v):.12g}" for v in values)


def add_body(parent, name, joint, link, assets):
    xyz, quat = origin(joint)
    body = ET.SubElement(parent, "body", name=name, pos=vec(xyz), quat=vec(quat))
    inertial = link.find("inertial")
    if inertial is not None and "TCP_Link" not in name:
        ipos, iquat = origin(inertial)
        tensor = inertial.find("inertia")
        values = {k: float(tensor.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}
        inertia = np.array([[values['ixx'], values['ixy'], values['ixz']],
                            [values['ixy'], values['iyy'], values['iyz']],
                            [values['ixz'], values['iyz'], values['izz']]])
        inertial_rot = Rotation.from_quat(iquat[[1, 2, 3, 0]]).as_matrix()
        inertia = inertial_rot @ inertia @ inertial_rot.T
        ET.SubElement(body, "inertial", pos=vec(ipos),
                      mass=inertial.find("mass").get("value"),
                      fullinertia=vec([inertia[0, 0], inertia[1, 1], inertia[2, 2],
                                       inertia[0, 1], inertia[0, 2], inertia[1, 2]]))
    if joint.get("type") != "fixed":
        limit = joint.find("limit")
        ET.SubElement(body, "joint", name=joint.get("name"), type="hinge",
                      axis=joint.find("axis").get("xyz"),
                      range=f"{limit.get('lower')} {limit.get('upper')}",
                      damping="2", armature="0.02")
    visual = link.find("visual")
    if visual is not None:
        mesh = visual.find("geometry/mesh")
        if mesh is not None and "TCP_Link" not in name:
            filename = mesh.get("filename")
            prefix = "package://marvin_dual_arm/"
            if not filename.startswith(prefix):
                raise ValueError(f"Unsupported model mesh URI: {filename}")
            mesh_path = MODEL_DIR / filename[len(prefix):]
            if not mesh_path.is_file():
                raise FileNotFoundError(mesh_path)
            mesh_name = name + "_mesh"
            ET.SubElement(assets, "mesh", name=mesh_name, file=str(mesh_path),
                          scale=mesh.get("scale", "1 1 1"))
            vpos, vquat = origin(visual)
            ET.SubElement(body, "geom", name=name + "_visual", type="mesh",
                          mesh=mesh_name, pos=vec(vpos), quat=vec(vquat),
                          rgba=("0.8 0.82 0.86 1" if name.endswith("_L") else
                                "0.58 0.7 0.9 1" if name.endswith("_R") else "0.3 0.35 0.4 1"),
                          contype="0", conaffinity="0")
    return body


def hand_frame_axes(side):
    """Hand-root anatomical frame and direction toward the thumb base.

    Columns = [third, palm normal, finger direction]. The palm normal's sign
    follows the URDF's positive finger-flexion direction. The index-to-pinky
    row is mirrored between hands, so the cross-product order differs.
    """
    parsed = ET.parse(HAND_URDF[side]).getroot()
    bases = {}
    for joint in parsed.findall("joint"):
        name = joint.get("name")
        if "tip" in name or "joint1" not in name:
            continue
        digit_part = next(p for p in name.split("_") if "finger" in p)
        digit = int("".join(ch for ch in digit_part if ch.isdigit()))
        bases[digit], _ = origin(joint)
    four = np.mean([bases[i] for i in sorted(bases) if i != 1], axis=0)
    finger_dir = four / np.linalg.norm(four)                    # wrist -> knuckles
    row = bases[5] - bases[2]                                   # index -> pinky
    row -= np.dot(row, finger_dir) * finger_dir
    row /= np.linalg.norm(row)
    thumb = bases[1] - four
    thumb -= np.dot(thumb, finger_dir) * finger_dir
    thumb /= np.linalg.norm(thumb)
    if np.dot(thumb, row) > 0:                                  # thumb sits on the index side
        row = -row
    # Confirmed against finger3's positive flexion axes in the source URDF:
    # curl toward the palm, not the back of the hand. With fingers forward
    # and this normal down, the left thumb points right and vice versa.
    palm = np.cross(row, finger_dir) if side == "left" else np.cross(finger_dir, row)
    third = np.cross(palm, finger_dir)
    return np.column_stack([third / np.linalg.norm(third), palm, finger_dir]), thumb


def hand_desired_world_axes(side):
    """Hand orientation matching the standing pose: forearms reach forward,
    palms down (双手向下). Same [third, palm, fingers] column order as
    hand_frame_axes; identical for both hands."""
    finger = ROBOT_TO_SIM @ np.array([1., 0., 0.])
    palm = ROBOT_TO_SIM @ np.array([0., 0., -1.])
    third = np.cross(palm, finger)
    return np.column_stack([third, palm, finger])


def hand_mount_quats():
    """Use the saved mounting from the accepted palms-down, thumbs-in model.

    Home-pose search must preserve this physical relationship. Refitting the
    hand attachment to each candidate would hide an incorrect wrist pose.
    The saved visual mounting has not been measured on the real hardware.
    """
    return load_hand_mounts()


def attach_hand(parent, side, mount_quat, assets, movable=False):
    """Attach the original hand hierarchy, optionally with its 20 joints."""
    parsed = ET.parse(HAND_URDF[side]).getroot()
    links = {link.get("name"): link for link in parsed.findall("link")}
    joints = parsed.findall("joint")
    children = {}
    for joint in joints:
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    child_links = {joint.find("child").get("link") for joint in joints}
    root_link = next(link_name for link_name in links if link_name not in child_links)
    def add_visual(body, link_name):
        visual = links[link_name].find("visual")
        if visual is None:
            return
        mesh = visual.find("geometry/mesh")
        if mesh is None:
            return
        filename = mesh.get("filename")
        rel = filename.replace(HAND_PACKAGE_PREFIX, "")
        mesh_file = HAND_MESH_DIR / rel
        if not mesh_file.exists():
            return
        mesh_name = f"{side}_hand_{Path(rel).stem}"
        if assets.find(f"mesh[@name='{mesh_name}']") is None:
            ET.SubElement(assets, "mesh", name=mesh_name, file=str(mesh_file))
        vpos, vquat = origin(visual)
        ET.SubElement(body, "geom", name=f"{side}_hand_{link_name}_visual",
                      type="mesh", mesh=mesh_name, pos=vec(vpos), quat=vec(vquat),
                      rgba=HAND_RGBA, contype="0", conaffinity="0")

    root_body = ET.SubElement(parent, "body", name=f"{side}_hand_{root_link}",
                              pos="0 0 0", quat=vec(mount_quat))
    add_visual(root_body, root_link)

    def recurse(parent_elem, link_name):
        for joint in children.get(link_name, []):
            child_name = joint.find("child").get("link")
            xyz, quat = origin(joint)
            body = ET.SubElement(parent_elem, "body", name=f"{side}_hand_{child_name}",
                                 pos=vec(xyz), quat=vec(quat))
            if movable and joint.get("type") != "fixed":
                limit = joint.find("limit")
                ET.SubElement(body, "joint", name=joint.get("name"), type="hinge",
                              axis=joint.find("axis").get("xyz"),
                              range=f"{limit.get('lower')} {limit.get('upper')}",
                              damping="0.01", armature="0.001")
                inertial = links[child_name].find("inertial")
                if inertial is None:
                    raise ValueError(f"Moving hand link lacks inertia: {child_name}")
                ipos, iquat = origin(inertial)
                tensor = inertial.find("inertia")
                v = {k: float(tensor.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}
                matrix = np.array([[v['ixx'],v['ixy'],v['ixz']], [v['ixy'],v['iyy'],v['iyz']],
                                   [v['ixz'],v['iyz'],v['izz']]])
                r = Rotation.from_quat(iquat[[1, 2, 3, 0]]).as_matrix()
                matrix = r @ matrix @ r.T
                ET.SubElement(body, "inertial", pos=vec(ipos), mass=inertial.find("mass").get("value"),
                              fullinertia=vec([matrix[0,0],matrix[1,1],matrix[2,2],matrix[0,1],matrix[0,2],matrix[1,2]]))
            add_visual(body, child_name)
            recurse(body, child_name)

    recurse(root_body, root_link)


def build_xml(mount_quats=None, home_joints=None, movable_hands=False):
    root = ET.Element("mujoco", model="marvin_dual_teleop")
    ET.SubElement(root, "compiler", angle="radian", inertiafromgeom="false",
                  balanceinertia="true")
    ET.SubElement(root, "option", timestep="0.005", gravity="0 0 -9.81")
    ET.SubElement(root, "visual")
    assets = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", diffuse="0.8 0.8 0.8")
    ET.SubElement(world, "geom", name="floor", type="plane", size="2 2 0.05", rgba="0.9 0.9 0.9 1")
    actuator = ET.SubElement(root, "actuator")
    keyframe = ET.SubElement(root, "keyframe")
    parsed = ET.parse(MODEL_URDF).getroot()
    links = {link.get("name"): link for link in parsed.findall("link")}
    children = {}
    for joint in parsed.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    joint_order = []
    visited = {"world"}

    def add_subtree(parent_body, parent_link):
        # Explicit branch order keeps qpos and actuators left J1..J7 then
        # right J1..J7, independently of <joint> declaration order in URDF.
        for joint in sorted(children.get(parent_link, []), key=lambda j: j.get("name")):
            child_name = joint.find("child").get("link")
            if child_name in visited:
                raise ValueError(f"Duplicate/cyclic URDF link {child_name}")
            visited.add(child_name)
            body = add_body(parent_body, child_name, joint, links[child_name], assets)
            for side, suffix in (("left", "L"), ("right", "R")):
                if child_name == f"Link4_{suffix}":
                    ET.SubElement(body, "site", name=f"{side}_elbow", size="0.012",
                                  rgba="0.9 0.5 0.1 1")
                elif child_name == f"TCP_Link_{suffix}":
                    ET.SubElement(body, "site", name=f"{side}_tcp", size="0.018",
                                  rgba="0.15 0.9 0.3 1")
                    if mount_quats is not None and HAND_URDF[side].exists():
                        attach_hand(body, side, mount_quats[side], assets, movable=movable_hands)
            if joint.get("type") != "fixed":
                name = joint.get("name")
                joint_order.append(name)
                ET.SubElement(actuator, "position", name=f"motor_{name}", joint=name,
                              kp="450", kv="40",
                              ctrlrange=f"{joint.find('limit').get('lower')} {joint.find('limit').get('upper')}")
            add_subtree(body, child_name)

    add_subtree(world, "world")
    expected = [f"Joint{i}_{suffix}" for suffix in ("L", "R") for i in range(1, 8)]
    if joint_order != expected or visited != set(links):
        raise ValueError("URDF must be a connected dual-arm tree with seven joints per arm")
    home_joints = HOME_JOINTS_DEG if home_joints is None else home_joints
    initial = np.deg2rad(home_joints["left"] + home_joints["right"])
    if initial.shape != (14,) or not np.isfinite(initial).all():
        raise ValueError("Home must contain seven finite joint angles per arm")
    for name, angle in zip(joint_order, initial):
        limit = parsed.find(f"joint[@name='{name}']/limit")
        if not float(limit.get("lower")) <= angle <= float(limit.get("upper")):
            raise ValueError(f"Home angle for {name} is outside the URDF limits")
    # Hand joints may be interleaved with arm branches in MuJoCo qpos order.
    arm_home = dict(zip(joint_order, initial))
    qpos = [arm_home[j.get("name")] if j.get("name") in arm_home else
            float(np.clip(0., *floats(j.get("range")))) for j in world.iter("joint")]
    ET.SubElement(keyframe, "key", name="home", qpos=vec(qpos), ctrl=vec(initial))
    return root


def build_model(home_joints=None, movable_hands=False):
    """Load the complete marvin_dual_arm URDF, including its stand and mounts.

    Hand mounts are fixed in configuration and independent of the home pose.
    Both hardware and simulation use the same selected joint-angle profile.
    """
    mounts = hand_mount_quats() if all(HAND_URDF[s].exists() for s in ("left", "right")) else None
    if movable_hands and mounts is None:
        raise FileNotFoundError("Both Wuji Hand descriptions are required for movable hands")
    xml = ET.tostring(build_xml(mounts, home_joints, movable_hands), encoding="unicode")
    return mujoco.MjModel.from_xml_string(xml)


class MarvinTeleop:
    def __init__(self, model, tracker_sns, pico_to_sim, scale=1.0, elbow_gain=.35):
        self.model = model
        self.data = mujoco.MjData(model)
        self.ik_data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, self.data, model.key("home").id)
        mujoco.mj_resetDataKeyframe(model, self.ik_data, model.key("home").id)
        mujoco.mj_forward(model, self.data)
        mujoco.mj_forward(model, self.ik_data)
        self.home = self.ik_data.qpos.copy()
        self.command = self.home.copy()
        self._reset_start = None
        self.tracker_sns = tracker_sns
        self.pico_to_sim = rotation_matrix(pico_to_sim)
        self.scale = scale
        if not math.isfinite(elbow_gain) or not 0. <= elbow_gain <= 1.:
            raise ValueError("elbow_gain must be between 0 and 1")
        self.elbow_gain = elbow_gain
        self.reference = None
        self.targets = {}
        self.last_frame = None
        self.last_fresh = time.monotonic()
        self.freshness_seconds = .25
        self.last_sns = set()
        self.site_ids = {side: {part: model.site(f"{side}_{part}").id for part in ("tcp", "elbow")}
                         for side in ("left", "right")}
        self.joint_ids = {side: [model.joint(f"Joint{i}_{side[0].upper()}").id for i in range(1, 8)]
                          for side in ("left", "right")}
        self.qpos_ids = {side: np.array([model.jnt_qposadr[j] for j in ids])
                         for side, ids in self.joint_ids.items()}
        self.dof_ids = {side: np.array([model.jnt_dofadr[j] for j in ids])
                        for side, ids in self.joint_ids.items()}
        self.arm_qpos_ids = np.concatenate([self.qpos_ids[side] for side in ("left", "right")])
        self.actuator_qpos_ids = np.array([model.jnt_qposadr[int(j)] for j in model.actuator_trnid[:, 0]])

    def arm_command(self):
        """Canonical 14-element stream; never include finger joints."""
        return self.command[self.arm_qpos_ids].copy()

    def sync_controls(self):
        self.data.ctrl[:] = self.command[self.actuator_qpos_ids]

    def capture_baseline(self):
        self.ik_data.qpos[:] = self.data.qpos
        mujoco.mj_forward(self.model, self.ik_data)
        self.baseline = {side: {part: (
            self.ik_data.site_xpos[site].copy(),
            Rotation.from_matrix(self.ik_data.site_xmat[site].reshape(3, 3)))
            for part, site in self.site_ids[side].items()} for side in ("left", "right")}

    def set_targets(self, targets, received_at=None):
        """Semantic target interface for Body input; no fake tracker serials."""
        if self.returning_home:
            return
        if set(targets) != {"left", "right"}:
            raise ValueError("Both arm targets are required")
        for position, rotation, elbow in targets.values():
            if (np.shape(position) != (3,) or np.shape(elbow) != (3,) or
                    not np.isfinite(position).all() or not np.isfinite(elbow).all() or
                    not isinstance(rotation, Rotation)):
                raise ValueError("Invalid arm target")
        self.targets = targets
        self.reference = {}  # BodyRetarget owns the human reference.
        self.last_fresh = time.monotonic() if received_at is None else received_at

    def accept(self, poses, frame):
        """Accept one coherent SDK frame indexed by serial number."""
        if self.returning_home or frame == self.last_frame or frame == 0:
            return False
        self.last_frame = frame
        self.last_sns = set(poses)
        expected = set(self.tracker_sns.values())
        if not expected.issubset(poses):
            self.reset_reference()
            return False
        for serial in expected:
            pose = np.asarray(poses[serial], dtype=float)
            if pose.shape != (7,) or not np.isfinite(pose).all() or abs(np.linalg.norm(pose[3:]) - 1) > 0.05:
                self.reset_reference()
                return False
        self.last_fresh = time.monotonic()
        if self.reference is None:
            self.reference = {sn: np.array(poses[sn], dtype=float) for sn in expected}
            self.capture_baseline()
            print("Four trackers acquired; teleoperation reference pose recorded.", flush=True)
        transform = Rotation.from_matrix(self.pico_to_sim)
        for side in ("left", "right"):
            wrist = np.asarray(poses[self.tracker_sns[f"{side}_wrist"]], dtype=float)
            arm = np.asarray(poses[self.tracker_sns[f"{side}_arm"]], dtype=float)
            ref_wrist = self.reference[self.tracker_sns[f"{side}_wrist"]]
            ref_arm = self.reference[self.tracker_sns[f"{side}_arm"]]
            wrist_pos, wrist_rot = self.baseline[side]["tcp"]
            arm_pos, _ = self.baseline[side]["elbow"]
            delta = Rotation.from_quat(wrist[3:]) * Rotation.from_quat(ref_wrist[3:]).inv()
            world_delta = transform * delta * transform.inv()
            self.targets[side] = (
                wrist_pos + self.scale * self.pico_to_sim @ (wrist[:3] - ref_wrist[:3]),
                world_delta * wrist_rot,
                arm_pos + self.scale * self.pico_to_sim @ (arm[:3] - ref_arm[:3]),
            )
        return True

    def reset_reference(self):
        """Hold the last joint command and rebase on the next complete frame."""
        self.reference = None
        self.targets.clear()
        self.command[self.arm_qpos_ids] = self.data.qpos[self.arm_qpos_ids]
        self.sync_controls()

    @property
    def returning_home(self):
        return self._reset_start is not None

    def reset_home(self, speed_deg_s=60.):
        """Pause tracking and return both arms to the selected home profile."""
        if not math.isfinite(speed_deg_s) or speed_deg_s <= 0:
            raise ValueError("Reset speed must be positive and finite")
        self.reset_reference()
        self.baseline = {}
        self._reset_start = self.command.copy()
        delta = float(np.max(np.abs(self.home[self.arm_qpos_ids] - self._reset_start[self.arm_qpos_ids])))
        self._reset_duration = max(1 / 90, 1.5 * delta / math.radians(speed_deg_s))
        self._reset_elapsed = 0.
        print("R: returning both arms to home; reference countdown starts after reset.", flush=True)

    def cancel_reset(self):
        """Pause an in-progress home move at the current command."""
        self._reset_start = None
        self.reset_reference()

    def diagnostic_lines(self):
        """Compare mapped targets to IK output in operator forward/left/up axes."""
        lines = []
        for side in ("left", "right"):
            if side not in self.targets:
                continue
            start = self.baseline[side]["tcp"][0]
            target = 100. * ROBOT_TO_SIM.T @ (self.targets[side][0] - start)
            actual = 100. * ROBOT_TO_SIM.T @ (
                self.data.site_xpos[self.site_ids[side]["tcp"]] - start)
            error = np.linalg.norm(target - actual)
            current_rot = Rotation.from_matrix(self.data.site_xmat[self.site_ids[side]["tcp"]].reshape(3, 3))
            angle = np.degrees((self.targets[side][1] * current_rot.inv()).magnitude())
            lines.append(f"{side}: goal {np.round(target, 1)} / model {np.round(actual, 1)}; error {error:.1f} cm / {angle:.1f} deg")
            q = self.command[self.qpos_ids[side]]
            limits = self.model.jnt_range[self.joint_ids[side]]
            margin = np.degrees(np.minimum(q - limits[:, 0], limits[:, 1] - q))
            near = ", ".join(f"J{i + 1} {v:.1f}deg" for i, v in enumerate(margin) if v < 5.)
            closest = int(np.argmin(margin))
            lines.append(f"{side} joints deg {np.round(np.degrees(q), 1)} | " +
                         (f"NEAR LIMIT: {near}" if near else f"min margin J{closest + 1}: {margin[closest]:.1f}deg"))
        return lines

    def solve(self, dt=1 / 90, max_speed_deg_s=120.):
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(max_speed_deg_s) or max_speed_deg_s <= 0:
            raise ValueError("Control dt and speed must be positive and finite")
        dt = min(dt, .04)
        if not self.targets:
            return
        self.ik_data.qpos[:] = self.command
        for _ in range(8):
            for side in ("left", "right"):
                mujoco.mj_forward(self.model, self.ik_data)
                tcp, elbow = self.site_ids[side]["tcp"], self.site_ids[side]["elbow"]
                target_pos, target_rot, target_elbow = self.targets[side]
                current_rot = Rotation.from_matrix(self.ik_data.site_xmat[tcp].reshape(3, 3))
                position_error = np.clip(target_pos - self.ik_data.site_xpos[tcp], -0.05, 0.05)
                rotation_error = (target_rot * current_rot.inv()).as_rotvec()
                elbow_error = np.clip(target_elbow - self.ik_data.site_xpos[elbow], -0.05, 0.05)
                jp = np.zeros((3, self.model.nv)); jr = np.zeros_like(jp)
                je = np.zeros_like(jp); unused = np.zeros_like(jp)
                mujoco.mj_jacSite(self.model, self.ik_data, jp, jr, tcp)
                mujoco.mj_jacSite(self.model, self.ik_data, je, unused, elbow)
                dofs = self.dof_ids[side]
                jac = np.vstack((jp[:, dofs], 0.5 * jr[:, dofs]))
                error = np.r_[position_error, 0.5 * rotation_error]
                qids = self.qpos_ids[side]
                q = self.ik_data.qpos[qids].copy()
                limits = self.model.jnt_range[self.joint_ids[side]]
                primary, secondary = wrist_and_elbow_steps(
                    jac, error, je[:, dofs], elbow_error, q, self.home[qids],
                    limits, self.elbow_gain)
                primary_q = np.clip(q + primary, limits[:, 0], limits[:, 1])
                self.ik_data.qpos[qids] = primary_q
                if np.linalg.norm(secondary) < 1e-9:
                    continue
                mujoco.mj_forward(self.model, self.ik_data)
                primary_pos_error = np.linalg.norm(target_pos - self.ik_data.site_xpos[tcp])
                primary_rot = Rotation.from_matrix(self.ik_data.site_xmat[tcp].reshape(3, 3))
                primary_rot_error = (target_rot * primary_rot.inv()).magnitude()
                # Null-space preservation is first-order only. Backtrack if
                # actual FK moves the wrist outside a 0.5 mm / 0.1 deg band,
                # or makes a larger primary error worse.
                for fraction in (1., .5, .25, .125):
                    self.ik_data.qpos[qids] = primary_q + fraction * secondary
                    mujoco.mj_forward(self.model, self.ik_data)
                    pos_error = np.linalg.norm(target_pos - self.ik_data.site_xpos[tcp])
                    rot = Rotation.from_matrix(self.ik_data.site_xmat[tcp].reshape(3, 3))
                    rot_error = (target_rot * rot.inv()).magnitude()
                    if (pos_error <= max(primary_pos_error, .0005) + 1e-8
                            and rot_error <= max(primary_rot_error, math.radians(.1)) + 1e-8):
                        break
                else:
                    self.ik_data.qpos[qids] = primary_q
        # The simulated command changes at a bounded joint rate.
        max_step = math.radians(max_speed_deg_s) * dt
        for qids in self.qpos_ids.values():
            delta = self.ik_data.qpos[qids] - self.command[qids]
            fraction = min(1., max_step / max(np.max(np.abs(delta)), 1e-12))
            self.command[qids] += fraction * delta
        self.sync_controls()

    def step(self, dt=1 / 90, max_speed_deg_s=120.):
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(max_speed_deg_s) or max_speed_deg_s <= 0:
            raise ValueError("Control dt and speed must be positive and finite")
        dt = min(dt, .04)
        if self.returning_home:
            self._reset_elapsed += dt
            progress = min(1., self._reset_elapsed / self._reset_duration)
            blend = progress * progress * (3. - 2. * progress)
            ids = self.arm_qpos_ids
            self.command[ids] = self._reset_start[ids] + blend * (self.home[ids] - self._reset_start[ids])
            self.data.qvel[:] = 0.
            if progress >= 1.:
                self.command[ids] = self.home[ids]
                self.ik_data.qpos[:] = self.command
                self.ik_data.qvel[:] = 0.
                mujoco.mj_forward(self.model, self.ik_data)
                self._reset_start = None
                print("Both arm commands reset to home.", flush=True)
        elif time.monotonic() - self.last_fresh > self.freshness_seconds:
            self.reset_reference()
        else:
            self.solve(dt, max_speed_deg_s)
        # MuJoCo is used as a kinematic viewer. The CAD inertias and visual
        # meshes are not a validated physics model for dynamic simulation.
        self.data.qpos[:] = self.command
        self.sync_controls()
        mujoco.mj_forward(self.model, self.data)


def read_trackers(sdk):
    return read_tracker_frame(sdk)[0]


def dispatch_command(controller, robot=None, dt=1 / 90, max_speed_deg_s=120.):
    """Single IK result for model and hardware; hardware performs unit conversion only."""
    controller.step(dt, max_speed_deg_s)
    command = controller.arm_command()
    if robot is not None:
        robot.write(command)
    return command


def draw_diagnostics(window, controller):
    with window.lock():
        scene = window.user_scn
        scene.ngeom = 0
        origin_xyz = controller.data.xpos[controller.model.body("dual_arm_mount").id] + np.array([0., 0., .25])
        colors = ([1., .2, .2, 1.], [.2, 1., .2, 1.], [.3, .5, 1., 1.])
        for i, color in enumerate(colors):
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3),
                               origin_xyz, np.eye(3).ravel(), np.array(color))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, .006,
                                origin_xyz, origin_xyz + .22 * ROBOT_TO_SIM[:, i])
            scene.ngeom += 1
        for side, color in (("left", [0., 1., 1., .65]), ("right", [1., .6, 0., .65])):
            if side in controller.targets:
                geom = scene.geoms[scene.ngeom]
                mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE,
                                   np.array([.015] * 3), controller.targets[side][0],
                                   np.eye(3).ravel(), np.array(color))
                scene.ngeom += 1


def model_joint_limits_deg(model):
    """Per-arm 7-joint limits (deg) from the MuJoCo model — backend safety clip."""
    limits = {}
    for side in ("left", "right"):
        ids = [model.joint(f"Joint{i}_{side[0].upper()}").id for i in range(1, 8)]
        limits[side] = np.degrees(model.jnt_range[ids]).tolist()
    return limits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-source", choices=("object", "body"), default="object",
                        help="Independent Object trackers or Full Body skeleton")
    parser.add_argument("--preview-body", action="store_true", help="Read-only 24-node Body preview")
    parser.add_argument("--body-config", type=Path,
                        default=ROOT / "src/input_devices/pico_input/config/pico_body.yaml")
    parser.add_argument("--body-reference", type=Path,
                        default=ROOT / ".local/pico-body-reference.json")
    parser.add_argument("--body-scale", type=float, default=None,
                        help="Override the Body config's translation gain")
    parser.add_argument("--replay", type=Path, help="Replay a Body JSONL recording (sim only)")
    parser.add_argument("--hand-input", choices=("none", "ros"), default="none",
                        help="Body mode: optional retargeted finger targets over ROS")
    parser.add_argument("--control-file", type=Path,
                        help="Body mode: append JSON lines with action pause/resume/reset/stop")
    parser.add_argument("--headless", action="store_true", help="Run without a GUI for checks")
    parser.add_argument("--duration", type=float, default=0, help="Seconds to run (0: until window closes)")
    parser.add_argument("--live-duration", type=float, default=0,
                        help="Stop this many seconds after the first tracker reference is recorded")
    parser.add_argument("--scale", type=float, default=1.0, help="Tracker translation scale")
    parser.add_argument("--elbow-gain", type=float, default=.35,
                        help="Elbow null-space guide gain, 0 disables it (default .35); wrist has priority")
    parser.add_argument("--home-profile", choices=home_profile_names(), default="default",
                        help="Shared sim/hardware home posture; default is the evaluated teleop pose")
    parser.add_argument("--demo", action="store_true", help="Use moving synthetic tracker poses")
    parser.add_argument("--backend", choices=("sim", "robot", "both"), default="sim",
                        help="Where joint targets go: MuJoCo sim, real Tianji arms, or both")
    parser.add_argument("--tracker-yaw", type=float, default=None,
                        help="Explicit manual yaw override; otherwise use saved motion calibration")
    parser.add_argument("--calibrate", action="store_true",
                        help="Record operator forward/left/up motions before starting teleop")
    parser.add_argument("--calibration-file", type=Path, default=DEFAULT_ALIGNMENT,
                        help="Shared tracker-axis calibration for sim/robot/both")
    parser.add_argument("--ref-delay", type=float, default=5.0,
                        help="Seconds to assume the robot reference posture after tracking arrives")
    parser.add_argument("--record", type=Path,
                        help="Write tracker inputs, joint limits and IK errors to a new JSONL file")
    parser.add_argument("--robot-ip", default=None,
                        help="Tianji controller IP (default: robot_ip from tianji_robot.yaml)")
    args = parser.parse_args()
    if not math.isfinite(args.scale) or args.scale <= 0:
        parser.error("--scale must be positive and finite")
    if not math.isfinite(args.elbow_gain) or not 0 <= args.elbow_gain <= 1:
        parser.error("--elbow-gain must be between 0 and 1")
    if not math.isfinite(args.ref_delay) or args.ref_delay < 0:
        parser.error("--ref-delay must be nonnegative and finite")
    if not math.isfinite(args.live_duration) or args.live_duration < 0:
        parser.error("--live-duration must be nonnegative and finite")
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("--duration must be nonnegative and finite")
    if args.input_source == "body":
        if args.calibrate or args.tracker_yaw is not None or args.calibration_file != DEFAULT_ALIGNMENT:
            parser.error("Body uses its own chest frame/reference; Object direction calibration is not used")
        if args.demo and args.replay:
            parser.error("Choose either --demo or --replay")
        if args.backend != "sim" and (args.demo or args.replay or args.preview_body):
            parser.error("Body demo, replay and preview are simulation-only")
        if args.backend != "sim" and not args.robot_ip:
            parser.error("Body hardware output requires an explicit --robot-ip")
        if args.preview_body and args.hand_input != "none":
            parser.error("Body preview does not consume hand commands")
        from body_teleop import run
        run(args)
        return
    if args.preview_body or args.replay or args.hand_input != "none" or args.body_scale is not None or args.control_file:
        parser.error("Body preview/replay/hand input require --input-source body")
    if args.tracker_yaw is not None and not math.isfinite(args.tracker_yaw):
        parser.error("--tracker-yaw must be finite")
    if args.calibrate and (args.tracker_yaw is not None or args.demo):
        parser.error("--calibrate cannot be combined with --tracker-yaw or --demo")
    if args.demo and args.backend != "sim":
        parser.error("--demo is only available with --backend sim")
    config = yaml.safe_load(TRACKER_CONFIG.read_text())["pico_input_node"]["ros__parameters"]
    sns = {role: str(config[f"tracker_sn_{role}"]).strip() for role in ROLES}
    if len(set(sns.values())) != 4 or any(not sn or sn.startswith("YOUR_") for sn in sns.values()):
        parser.error("Set four unique tracker_sn_* values in pico_input.yaml")
    robot_cfg = yaml.safe_load(ROBOT_CONFIG.read_text())
    pico_to_robot = rotation_matrix(robot_cfg["pico_to_robot"])
    needs_calibration = args.calibrate
    if args.tracker_yaw is not None:
        pico_to_robot = Rotation.from_euler("z", args.tracker_yaw, degrees=True).as_matrix() @ pico_to_robot
        alignment_label = f"Manual yaw {args.tracker_yaw:g} deg"
    elif args.demo:
        alignment_label = "Demo axes"
    elif args.calibration_file.exists() and not needs_calibration:
        try:
            pico_to_robot = load_alignment(args.calibration_file, sns)
        except (ValueError, KeyError, OSError) as exc:
            parser.error(f"{exc} Use --calibrate to replace this calibration.")
        alignment_label = "Saved operator calibration"
    else:
        needs_calibration = True
    if needs_calibration and (args.headless or args.backend == "robot"):
        parser.error("先运行 tools/marvin_sim.sh --calibrate，在仿真中保存方向标定。")
    robot = None
    sdk = None
    recorder = None
    try:
        if not args.demo:
            import xrobotoolkit_sdk as sdk
            sdk.init()
            print("Waiting for Motion Trackers: Object mode / Send.", flush=True)
            print("Frame timing: use Motion timestamp when nonzero, otherwise overall packet timestamp.", flush=True)
        if needs_calibration:
            from calibration import calibrate
            pico_to_robot = calibrate(sdk, sns, args.calibration_file)
            alignment_label = "Operator motion calibration"

        pico_to_sim = ROBOT_TO_SIM @ pico_to_robot
        print(f"Shared teleop core | backend={args.backend} | {alignment_label}", flush=True)
        print("Tracker -> operator (X forward, Y left, Z up):\n" +
              np.array2string(pico_to_robot, precision=4), flush=True)
        home_joints = load_home_joints(profile=args.home_profile)
        print(f"URDF: {MODEL_URDF}\nHome profile: {args.home_profile}\nHome degrees: {home_joints}", flush=True)
        model = build_model(home_joints)
        controller = MarvinTeleop(model, sns, pico_to_sim, args.scale, args.elbow_gain)
        if args.record is not None:
            from diagnostics import TeleopRecorder
            recorder = TeleopRecorder(args.record, controller)
        if args.backend in ("robot", "both"):
            from tianji_backend import TianjiJointBackend
            robot_ip = args.robot_ip or robot_cfg.get("robot_ip", "192.168.1.190")
            robot = TianjiJointBackend(robot_ip, home_joints,
                                      limits_deg=model_joint_limits_deg(model))

        start = time.monotonic()
        frames = 0
        live_started = None
        begin_at = None
        input_frame = None
        input_at = float("-inf")
        keys = SimpleQueue()
        activity = TrackerActivity(sns)
        tracker_states = {}
        def next_frame():
            if not args.demo:
                return read_tracker_frame(sdk)
            t = time.monotonic() - start
            poses = {serial: [0.2 * (i % 2) + 0.04 * math.sin(t),
                             1.0 + 0.03 * math.sin(0.7 * t),
                             -0.3 + 0.03 * math.cos(t + i), 0, 0, 0, 1]
                     for i, serial in enumerate(sns.values())}
            return poses, int((t + 1) * 1e9)

        def tick():
            nonlocal frames, begin_at, input_frame, input_at, live_started
            while not keys.empty():
                key = keys.get()
                if key == ord("R"):
                    controller.reset_home()
                    begin_at = None
                elif key == ord("E"):
                    controller.elbow_gain = 0. if controller.elbow_gain else (args.elbow_gain or .35)
                    print(f"Wrist priority IK: elbow guide={controller.elbow_gain:g}", flush=True)
            poses, frame = next_frame()
            now = time.monotonic()
            activity.observe(poses, frame, now)
            for role in ROLES:
                status, age = activity.status(role, now)
                if tracker_states.get(role) != status:
                    tracker_states[role] = status
                    detail = f" ({age:.1f}s)" if age is not None and status != "UPDATING" else ""
                    print(f"Tracker {role} [{sns[role][-5:]}]: {status}{detail}", flush=True)
            if frame and frame != input_frame:
                input_frame, input_at = frame, now
            complete = bool(frame) and now - input_at < .25 and set(sns.values()).issubset(poses)
            if controller.returning_home or (controller.reference is None and not complete):
                begin_at = None
            if not controller.returning_home and begin_at is None and complete:
                begin_at = time.monotonic() + (0. if args.demo else args.ref_delay)
                print(f"Assume reference posture; capturing in {0 if args.demo else args.ref_delay:g}s.", flush=True)
            if complete and begin_at is not None and time.monotonic() >= begin_at:
                if controller.accept(poses, frame):
                    frames += 1
                    if live_started is None:
                        live_started = time.monotonic()
                        if args.live_duration:
                            print(f"Recording operation for {args.live_duration:g}s from NOW.", flush=True)
                elif controller.reference is None:
                    begin_at = None
            was_ready = controller.reference is not None
            dispatch_command(controller, robot)
            if was_ready and controller.reference is None:
                begin_at = None
            if recorder is not None:
                recorder.record(controller, poses, frame)

        def keep_running():
            now = time.monotonic()
            return ((args.duration <= 0 or now - start < args.duration)
                    and (args.live_duration <= 0 or live_started is None
                         or now - live_started < args.live_duration))

        if args.headless or args.backend == "robot":
            while keep_running():
                tick()
                time.sleep(1 / 90)
        else:
            from mujoco import viewer
            with viewer.launch_passive(model, controller.data, key_callback=keys.put) as window:
                window.cam.distance = 2.2
                # From behind: robot left appears on screen left; forward is away.
                forward = ROBOT_TO_SIM[:, 0]
                window.cam.azimuth = math.degrees(math.atan2(-forward[1], -forward[0]))
                window.cam.elevation = -20
                window.cam.lookat[:] = controller.data.xpos[model.body("dual_arm_mount").id] + .15 * forward
                while window.is_running() and keep_running():
                    tick()
                    draw_diagnostics(window, controller)
                    ready = controller.reference is not None
                    countdown = max(0., begin_at - time.monotonic()) if begin_at is not None else args.ref_delay
                    lines = [f"{args.backend.upper()} | home={args.home_profile} | {alignment_label}",
                             "X FORWARD (red) | Y LEFT (green) | Z UP (blue)",
                             "View from behind. R: reset arms to home + re-record reference",
                             f"Wrist pose FIRST | elbow guide {controller.elbow_gain:g} | E: toggle elbow guide",
                             ("RESET: returning both arms to home; tracking paused" if controller.returning_home else
                              "LIVE: goal / model TCP delta [X Y Z], cm" if ready else
                              f"Waiting for trackers / reference: {countdown:.1f}s")]
                    if args.live_duration and live_started is not None:
                        remaining = max(0., args.live_duration - (time.monotonic() - live_started))
                        lines.insert(0, f"RECORDING: {remaining:.1f}s remaining (window closes automatically)")
                    lines.extend(controller.diagnostic_lines())
                    lines.extend(activity.diagnostic_lines())
                    window.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                                      mujoco.mjtGridPos.mjGRID_TOPLEFT, "\n".join(lines), ""))
                    window.sync()
                    time.sleep(1 / 90)
        print(f"Teleop finished: {frames} valid tracker frames; qpos={controller.data.qpos.tolist()}")
        if frames == 0:
            raise RuntimeError("No Motion Tracker data; check Object mode, Send, and PC Service")
    finally:
        if robot is not None:
            robot.close()
        if sdk is not None:
            sdk.close()
        if recorder is not None:
            recorder.close()


if __name__ == "__main__":
    main()
