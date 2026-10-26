import importlib.util
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


spec = importlib.util.spec_from_file_location("marvin_teleop", Path(__file__).with_name("teleop.py"))
teleop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(teleop)


def make_controller():
    sns = {role: role for role in ("left_wrist", "right_wrist", "left_arm", "right_arm")}
    world = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
    return teleop.MarvinTeleop(teleop.build_model(), sns, world)


def poses():
    return {role: [0.1 * i, 1, -0.3, 0, 0, 0, 1]
            for i, role in enumerate(("left_wrist", "right_wrist", "left_arm", "right_arm"))}


def test_all_four_trackers_drive_both_arms_with_joint_limits():
    controller = make_controller()
    reference = poses()
    assert not controller.accept({"left_wrist": reference["left_wrist"]}, 1)
    assert controller.accept(reference, 2)
    home = controller.home.copy()
    moving = poses()
    moving["left_wrist"][0] += 0.12
    moving["right_wrist"][2] += 0.1
    moving["left_arm"][1] += 0.08
    moving["right_arm"][1] -= 0.08
    assert controller.accept(moving, 3)
    for _ in range(20):
        controller.step()
    assert np.linalg.norm(controller.command[:7] - home[:7]) > 0.01
    assert np.linalg.norm(controller.command[7:] - home[7:]) > 0.01
    for side in ("left", "right"):
        joints = controller.joint_ids[side]
        q = controller.command[controller.qpos_ids[side]]
        limits = controller.model.jnt_range[joints]
        assert np.all(q >= limits[:, 0]) and np.all(q <= limits[:, 1])
    assert np.isfinite(controller.data.qpos).all()


def test_invalid_or_stale_data_releases_reference_and_holds_pose():
    controller = make_controller()
    assert controller.accept(poses(), 1)
    assert not controller.accept(poses(), 1)
    invalid = poses()
    invalid["right_arm"][3:] = [0, 0, 0, 0]
    assert not controller.accept(invalid, 2)
    assert controller.reference is None
    assert not controller.targets
    assert controller.accept(poses(), 3)
    controller.last_fresh = time.monotonic() - 1
    controller.step()
    assert controller.reference is None
    assert not controller.targets
    np.testing.assert_allclose(controller.command, controller.data.qpos)


def test_standing_pose_upper_arms_down_forearms_forward():
    """Evaluated home: modest upper-arm abduction, wrists forward, palms down."""
    model = teleop.build_model()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    for side in ("left", "right"):
        sgn = 1 if side == "left" else -1
        tcp = data.site_xpos[model.site(f"{side}_tcp").id]
        elb = data.site_xpos[model.site(f"{side}_elbow").id]
        shoulder = data.xpos[model.body(f"Link1_{side[0].upper()}").id]
        # Work in robot forward/left/up, independent of assembly placement.
        elbow_relative = teleop.ROBOT_TO_SIM.T @ (elb - shoulder)
        forearm = teleop.ROBOT_TO_SIM.T @ (tcp - elb)
        assert 0.02 < elbow_relative[0] < .08
        assert .10 < sgn * elbow_relative[1] < .16
        assert -.40 < elbow_relative[2] < -.34
        assert .36 < forearm[0] < .43
        assert abs(forearm[2]) < .04
        # Elbow remains bent, with room for extension and flexion.
        upper = elb - shoulder
        fore = tcp - elb
        cosang = np.dot(upper, fore) / np.linalg.norm(upper) / np.linalg.norm(fore)
        assert 70 < np.rad2deg(np.arccos(np.clip(cosang, -1, 1))) < 110
        joints = [model.joint(f"Joint{i}_{side[0].upper()}").id for i in range(1, 8)]
        q = data.qpos[[model.jnt_qposadr[j] for j in joints]]
        limits = model.jnt_range[joints]
        assert np.all(q >= limits[:, 0]) and np.all(q <= limits[:, 1])


def test_wujihand_mounted_on_tcp_as_passive_reference():
    """Wuji Hand bodies hang off each arm TCP; fixed joints add no DOFs; at
    the standing keyframe the fingers point forward and palms face down."""
    model = teleop.build_model()
    if not teleop.HAND_URDF["left"].exists():
        return  # hand description not cloned on this checkout
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    assert model.nq == 14  # all finger joints are fixed
    for side, palm in (("left", "left_palm_link"), ("right", "right_palm_link")):
        hand = model.body(f"{side}_hand_{palm}")
        tcp_body = model.body(f"TCP_Link_{side[0].upper()}")
        assert model.body_parentid[hand.id] == tcp_body.id
        palm_geom = model.geom(f"{side}_hand_{palm}_visual")  # palm mesh renders
        assert palm_geom.id >= 0
        np.testing.assert_allclose(data.xpos[hand.id], data.xpos[tcp_body.id], atol=0.02)
        # Anatomical axes live in the link frame; project them to world.
        link_rot = data.xmat[hand.id].reshape(3, 3)
        frame, _ = teleop.hand_frame_axes(side)
        np.testing.assert_allclose(teleop.ROBOT_TO_SIM.T @ link_rot @ frame[:, 2], [1, 0, 0], atol=0.05)
        np.testing.assert_allclose(teleop.ROBOT_TO_SIM.T @ link_rot @ frame[:, 1], [0, 0, -1], atol=0.05)


def test_home_thumb_positions_and_finger_curl_face_inward_and_down():
    """Check URDF anatomy independently of the hand_frame_axes convention.

    The previous test used the same incorrect palm normal as the renderer
    and passed with thumbs outward. Actual thumb tips and positive finger
    flexion distinguish the palm from the back of the hand.
    """
    if not all(teleop.HAND_URDF[s].exists() for s in ("left", "right")):
        return
    model = teleop.build_model()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    for side, inward_sign in (("left", -1), ("right", 1)):
        palm = model.body(f"{side}_hand_{side}_palm_link").id
        thumb = model.body(f"{side}_hand_{side}_finger1_tip_link").id
        middle = model.body(f"{side}_hand_{side}_finger3_tip_link").id
        thumb_from_wrist = teleop.ROBOT_TO_SIM.T @ (data.xpos[thumb] - data.xpos[palm])
        assert inward_sign * thumb_from_wrist[1] > 0.05
        assert (teleop.ROBOT_TO_SIM.T @ (data.xpos[middle] - data.xpos[palm]))[0] > 0.10

        source = ET.parse(teleop.HAND_URDF[side]).getroot()
        joint = source.find(f"joint[@name='{side}_finger3_joint1']")
        child = model.body(f"{side}_hand_{joint.find('child').get('link')}").id
        axis_local = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        axis_world = data.xmat[child].reshape(3, 3) @ axis_local
        curl_tangent = np.cross(axis_world, data.xpos[middle] - data.xpos[child])
        assert curl_tangent[2] < -0.05  # fingers close toward ground / palm


def test_model_joint_limits_deg_match_model():
    limits = teleop.model_joint_limits_deg(teleop.build_model())
    for side in ("left", "right"):
        assert len(limits[side]) == 7
        lo, hi = np.array(limits[side]).T
        assert np.all(lo < hi)
        assert lo.min() >= -180.0 and hi.max() <= 180.0


def test_tianji_backend_clip_and_smoothstep():
    spec = importlib.util.spec_from_file_location(
        "tianji_backend", Path(__file__).with_name("tianji_backend.py"))
    backend = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(backend)

    assert backend.smoothstep(0.0) == 0.0
    assert backend.smoothstep(1.0) == 1.0
    assert abs(backend.smoothstep(0.5) - 0.5) < 1e-9

    # Exercise the safety clip without touching hardware (no __init__).
    unit = backend.TianjiJointBackend.__new__(backend.TianjiJointBackend)
    unit._limits = backend.DEFAULT_JOINT_LIMITS_DEG
    clipped = unit._clip("left", np.array([-400.0, 0.0, 0.0, 200.0, 0.0, 0.0, 0.0]))
    assert clipped[0] == -178.0
    assert clipped[3] == 60.0
    assert clipped[1] == 0.0

    # The SDK modules must be loadable without the ROS2 environment.
    Marvin_Robot, DCSS = backend.load_sdk()
    assert hasattr(Marvin_Robot, "connect")
    dcss = DCSS()
