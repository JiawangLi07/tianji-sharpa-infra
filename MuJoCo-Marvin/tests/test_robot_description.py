"""New assembly transforms and exact home joints, independent of controller IK."""

import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from mujoco_marvin import teleop, tianji_backend
from mujoco_marvin.robot_description import MODEL_URDF, load_home_joints

from conftest import REAL_MODEL, requires_hands, requires_real_model


EXPECTED_HOME = {
    "left": [-94.16, 70.01, 106.42, -97.91, -20.45, 5.88, 18.17],
    "right": [94.16, 70.01, -106.42, -97.91, 20.45, 5.88, -18.17],
}
BASELINE_HOME = {
    "left": [-90., 90., 90., -90., 0., 0., 0.],
    "right": [90., 90., -90., -90., 0., 0., 0.],
}


def reference_fk(joints):
    """Compose all URDF transforms directly, without the MuJoCo converter."""
    source = ET.parse(MODEL_URDF).getroot()
    children = {}
    for joint in source.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    transforms = {"world": np.eye(4)}
    def visit(parent):
        for joint in children.get(parent, []):
            o = joint.find("origin")
            transform = np.eye(4)
            if o is not None:
                transform[:3, 3] = np.fromstring(o.get("xyz", "0 0 0"), sep=" ")
                transform[:3, :3] = Rotation.from_euler(
                    "xyz", np.fromstring(o.get("rpy", "0 0 0"), sep=" ")).as_matrix()
            if joint.get("type") != "fixed":
                motion = np.eye(4)
                motion[:3, :3] = Rotation.from_rotvec(
                    np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                    * joints[joint.get("name")]).as_matrix()
                transform = transform @ motion
            child = joint.find("child").get("link")
            transforms[child] = transforms[parent] @ transform
            visit(child)
    visit("world")
    return transforms


@pytest.mark.parametrize("perturbation", [0., .13])
def test_full_assembly_matches_urdf_fk_at_home_and_away(model, perturbation):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    data.qpos[:] += perturbation * np.sin(np.arange(model.nq))
    mujoco.mj_forward(model, data)
    joint_values = {model.joint(i).name: data.qpos[model.jnt_qposadr[i]] for i in range(model.njnt)}
    expected = reference_fk(joint_values)
    for name, transform in expected.items():
        body = model.body(name).id
        np.testing.assert_allclose(data.xpos[body], transform[:3, 3], atol=1e-8)
        np.testing.assert_allclose(data.xmat[body].reshape(3, 3), transform[:3, :3], atol=1e-8)
    # The supplied stand and mount render as meshes; the synthetic test model
    # carries no meshes, so this is asserted only for the vendor CAD.
    if REAL_MODEL:
        assert model.geom("base_stand_visual").type == mujoco.mjtGeom.mjGEOM_MESH
        assert model.geom("dual_arm_mount_visual").type == mujoco.mjtGeom.mjGEOM_MESH


def test_home_matches_request_and_has_explicit_left_then_right_order(model):
    assert load_home_joints() == EXPECTED_HOME
    assert teleop.HOME_JOINTS_DEG == EXPECTED_HOME
    names = [f"Joint{i}_{side}" for side in ("L", "R") for i in range(1, 8)]
    assert [model.joint(i).name for i in range(model.njnt)] == names
    assert [model.joint(int(model.actuator_trnid[i, 0])).name for i in range(model.nu)] == names
    expected = EXPECTED_HOME["left"] + EXPECTED_HOME["right"]
    np.testing.assert_allclose(np.degrees(model.key("home").qpos), expected, atol=1e-8)
    np.testing.assert_allclose(np.degrees(model.key("home").ctrl), expected, atol=1e-8)


@requires_real_model
@requires_hands
def test_original_home_retained_and_hand_mount_independent_of_selected_home(model):
    baseline = load_home_joints(profile="elbows_90")
    assert baseline == BASELINE_HOME
    baseline_model = teleop.build_model(baseline)
    np.testing.assert_allclose(np.degrees(baseline_model.key("home").qpos),
                               baseline["left"] + baseline["right"], atol=1e-8)
    for side in ("left", "right"):
        name = f"{side}_hand_{side}_palm_link"
        np.testing.assert_allclose(model.body(name).quat, baseline_model.body(name).quat, atol=1e-12)


@pytest.mark.parametrize("profile", ["default", "elbows_90"])
def test_hardware_ramp_sends_same_home_as_model(monkeypatch, model, profile):
    class FakeRobot:
        def __init__(self):
            self.frame = 0
            self.commands = {}
            self.state = 0
        def connect(self, _ip): return 1
        def clear_set(self): pass
        def clear_error(self, _arm): pass
        def send_cmd(self): pass
        def set_tool(self, **kwargs): pass
        def set_joint_kd_params(self, **kwargs): pass
        def set_impedance_type(self, **kwargs): pass
        def set_state(self, arm, state): self.state = state
        def set_vel_acc(self, **kwargs): pass
        def set_joint_cmd_pose(self, arm, joints): self.commands[arm] = joints
        def subscribe(self, _dcss):
            self.frame += 1
            return {"outputs": [{"frame_serial": self.frame,
                                  "fb_joint_pos": self.commands.get(arm, [0.] * 7)}
                                 for arm in ("A", "B")],
                    "states": [{"cur_state": self.state}] * 2}
        def release_robot(self): pass
    monkeypatch.setattr(tianji_backend, "load_sdk", lambda *a, **k: (FakeRobot, object))
    monkeypatch.setattr(tianji_backend.time, "sleep", lambda _s: None)
    home = load_home_joints(profile=profile)
    # Default construction reads the shared configuration itself, while an
    # explicitly selected profile is passed by the unified main routine.
    override = {} if profile == "default" else {"home_deg": home}
    backend = tianji_backend.TianjiJointBackend("no-network",
        limits_deg=teleop.model_joint_limits_deg(model), **override)
    np.testing.assert_allclose(backend.robot.commands["A"], home["left"])
    np.testing.assert_allclose(backend.robot.commands["B"], home["right"])


def test_hardware_refuses_ready_when_home_feedback_does_not_match():
    backend = tianji_backend.TianjiJointBackend.__new__(tianji_backend.TianjiJointBackend)
    backend.read_joints_deg = lambda: ([0.] * 7, [0.] * 7)
    with pytest.raises(RuntimeError, match="did not reach shared home"):
        backend._wait_for_home(EXPECTED_HOME, timeout=0.)


def test_home_feedback_rejects_nan_and_accepts_small_tracking_error():
    backend = tianji_backend.TianjiJointBackend.__new__(tianji_backend.TianjiJointBackend)
    backend.read_joints_deg = lambda: ([np.nan] * 7, EXPECTED_HOME["right"])
    with pytest.raises(RuntimeError, match="Invalid joint feedback"):
        backend._wait_for_home(EXPECTED_HOME, timeout=0.)
    backend.read_joints_deg = lambda: (np.array(EXPECTED_HOME["left"]) + .5, EXPECTED_HOME["right"])
    backend._wait_for_home(EXPECTED_HOME, timeout=0.)
