"""Direction and backend regressions; no SDK or robot connection is created."""

from types import SimpleNamespace

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import teleop
from tracking import (
    ROBOT_TO_SIM, ROLES, TrackerActivity, fit_alignment, load_alignment, read_tracker_frame,
    save_alignment,
)
from tianji_backend import TianjiJointBackend


@pytest.fixture(scope="module")
def model():
    return teleop.build_model()


@pytest.mark.parametrize("angles", [[0, 0, 0], [18, -27, 92], [-80, 120, -15]])
def test_calibration_handles_rotated_tracking_origin(angles):
    # Manufacture measurements from a separate known tracking orientation.
    human_to_tracker = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
    strokes = (human_to_tracker @ np.diag([.13, .20, .16])).T
    transform, errors = fit_alignment(strokes)
    np.testing.assert_allclose(transform @ human_to_tracker, np.eye(3), atol=1e-12)
    np.testing.assert_allclose(errors, 0, atol=2e-6)


@pytest.mark.parametrize("strokes", [
    [[.2, 0, 0], [.2, 0, 0], [0, 0, .2]],  # same movement twice
    [[.2, 0, 0], [0, -.2, 0], [0, 0, .2]],  # called right movement "left"
    [[.001, 0, 0], [0, .2, 0], [0, 0, .2]],  # insufficient displacement
])
def test_calibration_rejects_ambiguous_directions(strokes):
    with pytest.raises(ValueError):
        fit_alignment(strokes)


def test_calibration_file_carries_roles_and_rotation(tmp_path):
    sns = dict(zip(ROLES, ("a", "b", "c", "d")))
    strokes = np.eye(3) * .15
    transform, errors = fit_alignment(strokes)
    path = tmp_path / "axes.json"
    save_alignment(path, transform, sns, strokes, errors)
    np.testing.assert_allclose(load_alignment(path, sns), transform)
    with pytest.raises(ValueError):
        load_alignment(path, {**sns, "left_wrist": "new-device"})


def make_controller(model, matrix):
    return teleop.MarvinTeleop(model, {r: r for r in ROLES}, matrix)


def stationary_poses():
    return {role: np.array([.1 * i, .5, -.3, 0, 0, 0, 1.]) for i, role in enumerate(ROLES)}


@pytest.mark.parametrize("axis", [0, 1, 2])
@pytest.mark.parametrize("side", ["left", "right"])
def test_operator_axes_reach_matching_robot_axes(model, side, axis):
    human_to_tracker = Rotation.from_euler("xyz", [15, -20, 95], degrees=True).as_matrix()
    calibrated, _ = fit_alignment((human_to_tracker @ (.15 * np.eye(3))).T)
    controller = make_controller(model, ROBOT_TO_SIM @ calibrated)
    reference = stationary_poses()
    controller.accept(reference, 1)
    initial_tcp = controller.data.site_xpos[controller.site_ids[side]["tcp"]].copy()
    moving = stationary_poses()
    stroke = np.eye(3)[axis] * .025
    moving[f"{side}_wrist"][:3] += human_to_tracker @ stroke
    # Position and orientation both use the calibrated coordinate frame.
    turn = Rotation.from_rotvec(np.eye(3)[axis] * .04)
    moving[f"{side}_wrist"][3:] = Rotation.from_matrix(
        human_to_tracker @ turn.as_matrix() @ human_to_tracker.T).as_quat()
    controller.accept(moving, 2)
    goal = controller.targets[side]
    np.testing.assert_allclose(ROBOT_TO_SIM.T @ (goal[0] - initial_tcp), stroke, atol=1e-12)
    init_rotation = controller.baseline[side]["tcp"][1]
    delta = (goal[1] * init_rotation.inv()).as_matrix()
    np.testing.assert_allclose(ROBOT_TO_SIM.T @ delta @ ROBOT_TO_SIM, turn.as_matrix(), atol=1e-12)
    for _ in range(12):
        controller.solve()
        controller.data.qpos[:] = controller.command
        mujoco.mj_forward(model, controller.data)
    # IK must at least move in the requested half-space, independently of camera.
    achieved = ROBOT_TO_SIM.T @ (controller.data.site_xpos[controller.site_ids[side]["tcp"]] - initial_tcp)
    assert achieved[axis] > .005, achieved


def test_simulation_and_robot_adapter_receive_same_joint_stream(model):
    sim = make_controller(model, ROBOT_TO_SIM)
    hardware = make_controller(model, ROBOT_TO_SIM)
    backend = TianjiJointBackend.__new__(TianjiJointBackend)
    backend._limits = teleop.model_joint_limits_deg(model)
    commands = []
    backend._send_joints = lambda left, right: commands.append(np.r_[left, right])
    for frame in range(1, 7):
        poses = stationary_poses()
        poses["left_wrist"][:3] += [.008 * frame, .003 * frame, .004 * frame]
        poses["right_wrist"][:3] += [-.006 * frame, -.002 * frame, .003 * frame]
        poses["left_arm"][:3] += [.002 * frame, 0, .001 * frame]
        poses["right_arm"][:3] += [0, -.002 * frame, .001 * frame]
        sim.accept(poses, frame)
        hardware.accept(poses, frame)
        sim_command = teleop.dispatch_command(sim)
        hardware_command = teleop.dispatch_command(hardware, backend)
        np.testing.assert_allclose(hardware_command, sim_command, atol=1e-12)
        np.testing.assert_allclose(commands[-1], np.degrees(sim.data.qpos), atol=1e-10)


def test_missing_expected_serial_with_extra_device_holds(model):
    controller = make_controller(model, ROBOT_TO_SIM)
    poses = stationary_poses()
    controller.accept(poses, 1)
    poses["unknown"] = poses.pop("right_arm")
    assert not controller.accept(poses, 2)
    assert not controller.targets
    assert controller.reference is None


def test_motion_timestamp_takes_precedence_over_headset():
    sdk = SimpleNamespace(
        get_motion_timestamp_ns=lambda: 5, get_time_stamp_ns=lambda: 100,
        get_motion_tracker_serial_numbers=lambda: ["a"],
        get_motion_tracker_pose=lambda: [[1, 2, 3, 0, 0, 0, 1]],
        num_motion_data_available=lambda: 1,
    )
    poses, timestamp = read_tracker_frame(sdk)
    assert timestamp == 5
    assert "a" in poses


@pytest.mark.parametrize("motion_getter", [None, lambda: 0])
def test_valid_motion_without_its_own_timestamp_uses_packet_timestamp(motion_getter):
    sdk = SimpleNamespace(
        get_time_stamp_ns=lambda: 101,
        get_motion_tracker_serial_numbers=lambda: ["a"],
        get_motion_tracker_pose=lambda: [[1, 2, 3, 0, 0, 0, 1]],
        num_motion_data_available=lambda: 1,
    )
    if motion_getter is not None:
        sdk.get_motion_timestamp_ns = motion_getter
    poses, timestamp = read_tracker_frame(sdk)
    assert timestamp == 101
    np.testing.assert_allclose(poses["a"][:3], [1, 2, 3])


def test_frozen_nonzero_motion_timestamp_does_not_advance_with_headset():
    sdk = SimpleNamespace(
        get_motion_timestamp_ns=lambda: 5, get_time_stamp_ns=lambda: 100,
        get_motion_tracker_serial_numbers=lambda: ["a"],
        get_motion_tracker_pose=lambda: [[1, 2, 3, 0, 0, 0, 1]],
        num_motion_data_available=lambda: 1,
    )
    _, first = read_tracker_frame(sdk)
    sdk.get_time_stamp_ns = lambda: 200
    _, second = read_tracker_frame(sdk)
    assert first == second == 5


def test_activity_exposes_frozen_right_trackers_despite_new_packet_timestamps():
    activity = TrackerActivity({role: role for role in ROLES})
    poses = stationary_poses()
    activity.observe(poses, 1, now=0.)
    poses["left_wrist"][0] += .1
    poses["left_arm"][0] += .1
    activity.observe(poses, 2, now=3.)
    assert activity.status("left_wrist", now=3.)[0] == "UPDATING"
    assert activity.status("left_arm", now=3.)[0] == "UPDATING"
    assert activity.status("right_wrist", now=3.) == ("UNCHANGED", 3.)
    assert activity.status("right_arm", now=3.) == ("UNCHANGED", 3.)
    assert activity.status("right_wrist", now=3.3)[0] == "NO FRESH PACKETS"

    # A single tracker can recover without the other right tracker recovering.
    poses["right_wrist"][0] += .02
    activity.observe(poses, 3, now=4.)
    assert activity.status("right_wrist", now=4.) == ("UPDATING", 0.)
    assert activity.status("right_arm", now=4.) == ("UNCHANGED", 4.)


def test_activity_does_not_call_a_missing_tracker_live_or_refresh_repeated_frame():
    activity = TrackerActivity({role: role for role in ROLES})
    poses = stationary_poses()
    del poses["right_wrist"]
    activity.observe(poses, 1, now=0.)
    assert activity.status("right_wrist", now=0.) == ("NO DATA", None)
    activity.observe(poses, 1, now=2.)
    assert activity.status("left_wrist", now=2.)[0] == "NO FRESH PACKETS"
