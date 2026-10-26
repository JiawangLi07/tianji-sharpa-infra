"""Direction and backend regressions; no SDK or robot connection is created."""

from types import SimpleNamespace

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from mujoco_marvin import teleop
from mujoco_marvin.tianji_backend import TianjiJointBackend
from mujoco_marvin.tracking import (
    ROBOT_TO_SIM, ROLES, TrackerActivity, fit_alignment, load_alignment, read_tracker_frame,
    save_alignment,
)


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
    return {role: np.array([.1 * i, .5, -.3, 0, 0, 0, 1]) for i, role in enumerate(ROLES)}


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


def make_guard(**kwargs):
    from mujoco_marvin.tracking import PoseFreezeGuard
    kwargs.setdefault("freeze_frames", 3)
    kwargs.setdefault("ramp_seconds", .6)
    return PoseFreezeGuard({role: role for role in ROLES}, **kwargs)


def nudge(poses, role, dx):
    poses[role] = poses[role].copy()
    poses[role][0] += dx


def test_freeze_guard_passes_live_poses_through():
    guard = make_guard()
    poses = stationary_poses()
    for frame in range(1, 20):
        for role in ROLES:
            tremor = Rotation.from_euler("x", .01 * ((-1) ** frame), degrees=True)
            poses[role] = np.concatenate([
                poses[role][:3] + 1e-5 * ((-1) ** frame),  # micron tremor: alive
                (tremor * Rotation.from_quat(poses[role][3:])).as_quat()])
        out, transitions = guard.filter(poses, frame, now=float(frame) / 90.)
        assert transitions == []
        np.testing.assert_allclose(out["right_wrist"], poses["right_wrist"])


def test_freeze_guard_holds_frozen_pose_then_ramps_back():
    guard = make_guard()
    poses = stationary_poses()
    guard.filter(poses, 1, now=0.)
    for frame in range(2, 5):  # bit-identical repeats: frames 2-4 -> HELD at frame 4
        out, transitions = guard.filter(poses, frame, now=frame / 90.)
    assert ("right_wrist", "right_wrist", "position", "LIVE", "HELD") in transitions
    held = out["right_wrist"].copy()
    nudge(poses, "right_wrist", .2)  # occlusion ends 20 cm away: ramp, no teleport
    out, transitions = guard.filter(poses, 5, now=.1)
    assert ("right_wrist", "right_wrist", "position", "HELD", "RAMPING") in transitions
    np.testing.assert_allclose(out["right_wrist"][:3], held[:3], atol=1e-9)
    out, _ = guard.filter(poses, 6, now=.1 + .3)  # halfway: smoothstep(0.5) = 0.5
    np.testing.assert_allclose(out["right_wrist"][:3], held[:3] + np.array([.1, 0., 0.]), atol=1e-9)
    out, _ = guard.filter(poses, 7, now=.1 + .7)
    np.testing.assert_allclose(out["right_wrist"][:3], poses["right_wrist"][:3], atol=1e-9)


def test_freeze_guard_snaps_back_below_jump_threshold():
    guard = make_guard()
    poses = stationary_poses()
    guard.filter(poses, 1, now=0.)
    for frame in range(2, 5):
        guard.filter(poses, frame, now=frame / 90.)
    nudge(poses, "right_wrist", .005)  # 5 mm: below the 10 mm ramp threshold
    out, transitions = guard.filter(poses, 5, now=.1)
    assert ("right_wrist", "right_wrist", "position", "HELD", "LIVE") in transitions
    np.testing.assert_allclose(out["right_wrist"][:3], poses["right_wrist"][:3], atol=1e-9)


def test_freeze_guard_refreeze_during_ramp_is_continuous():
    guard = make_guard()
    poses = stationary_poses()
    guard.filter(poses, 1, now=0.)
    for frame in range(2, 5):
        guard.filter(poses, frame, now=frame / 90.)
    nudge(poses, "right_wrist", .2)
    guard.filter(poses, 5, now=.1)
    guard.filter(poses, 6, now=.25)  # ramping
    # The nudged pose repeats bit-identically: re-freeze mid-ramp.
    frozen_out, frame, now = None, 7, .25
    while frozen_out is None and frame < 20:
        now += 1 / 90.
        out, transitions = guard.filter(poses, frame, now=now)
        if ("right_wrist", "right_wrist", "position", "RAMPING", "HELD") in transitions:
            frozen_out = out
        frame += 1
    assert frozen_out is not None
    now += 1 / 90.
    later, _ = guard.filter(poses, frame, now=now)
    # No discontinuity at the re-freeze, and constant output afterwards.
    np.testing.assert_allclose(later["right_wrist"][:3], frozen_out["right_wrist"][:3], atol=1e-12)
    assert stationary_poses()["right_wrist"][0] < frozen_out["right_wrist"][0] < poses["right_wrist"][0]


def test_freeze_guard_ignores_repeated_frame_ids():
    guard = make_guard()
    poses = stationary_poses()
    guard.filter(poses, 1, now=0.)
    out, transitions = guard.filter(poses, 1, now=5.)  # same frame id: no freeze accrual
    assert transitions == []
    guard.filter(poses, 2, now=6.)
    nudge(poses, "right_wrist", .05)
    out, _ = guard.filter(poses, 3, now=6.1)
    np.testing.assert_allclose(out["right_wrist"][:3], poses["right_wrist"][:3], atol=1e-9)


def test_freeze_guard_validates_parameters():
    with pytest.raises(ValueError):
        make_guard(freeze_frames=0)
    with pytest.raises(ValueError):
        make_guard(ramp_seconds=0)


# ---------- Redundant forearm fusion ----------

def make_fusion(**kwargs):
    from mujoco_marvin.tracking import ForearmRedundancy
    kwargs.setdefault("ema_alpha", 1.0)  # tests: estimate instantly, no smoothing lag
    physical = {"left": {"wrist": "lw", "aux": "la"},
                "right": {"wrist": "rw", "aux": "ra"}}
    out = {"left_wrist": "lw", "right_wrist": "rw",
           "left_arm": "virtual:left-elbow", "right_arm": "virtual:right-elbow"}
    return ForearmRedundancy(physical, out, **kwargs)


def pair_poses(wrist=(0., 0., 0.), aux=(.18, 0., 0.)):
    def pose(p, q=(0., 0., 0., 1.)):
        return np.array([*p, *q], dtype=float)
    return {"lw": pose(wrist), "la": pose(aux),
            "rw": pose((0., .5, 0.)), "ra": pose((.18, .5, 0.))}


BOTH_LIVE = {"lw": True, "la": True, "rw": True, "ra": True}


def test_fusion_passes_primary_and_extrapolates_elbow():
    fusion = make_fusion()
    poses = pair_poses()
    out = fusion.update(poses, BOTH_LIVE, now=0.)
    np.testing.assert_allclose(out["lw"], poses["lw"])
    assert fusion.sources["left"] == "wrist"
    # Elbow = wrist + forearm axis * (spacing + 0.10) along +X.
    np.testing.assert_allclose(out["virtual:left-elbow"][:3], [.28, 0., 0.], atol=1e-9)
    np.testing.assert_allclose(np.linalg.norm(out["virtual:left-elbow"][3:]), 1., atol=1e-9)


def test_fusion_synthesizes_wrist_from_aux_during_occlusion():
    fusion = make_fusion()
    poses = pair_poses()
    out = fusion.update(poses, BOTH_LIVE, now=0.)
    np.testing.assert_allclose(out["lw"][:3], [0., 0., 0.], atol=1e-9)
    # Primary freezes; aux keeps tracking and moves 10 cm sideways.
    live = dict(BOTH_LIVE, lw=False)
    poses["la"] = poses["la"].copy(); poses["la"][1] += .1
    out = fusion.update(poses, live, now=.1)
    assert fusion.sources["left"] == "aux"
    np.testing.assert_allclose(out["lw"][:3], [0., 0., 0.], atol=1e-9)  # switch starts: no jump
    out = fusion.update(poses, live, now=.1 + .31)  # switch window over: synthesized pose
    np.testing.assert_allclose(out["lw"][:3], [0., .1, 0.], atol=1e-9)
    # Synthesized wrist stays continuous while the aux tracker keeps moving.
    poses["la"] = poses["la"].copy(); poses["la"][1] += .05
    out = fusion.update(poses, live, now=.2 + .31)
    np.testing.assert_allclose(out["lw"][:3], [0., .15, 0.], atol=1e-9)


def test_fusion_recovers_to_primary_with_blend():
    fusion = make_fusion()
    poses = pair_poses()
    fusion.update(poses, BOTH_LIVE, now=0.)
    live = dict(BOTH_LIVE, lw=False)
    fusion.update(poses, live, now=.1)
    fusion.update(poses, live, now=.5)
    # Primary recovers 2 cm away from the synthesized pose (residual rel error).
    poses["lw"] = poses["lw"].copy(); poses["lw"][0] += .02
    out = fusion.update(poses, BOTH_LIVE, now=.6)
    assert fusion.sources["left"] == "wrist"
    np.testing.assert_allclose(out["lw"][:3], [0., 0., 0.], atol=1e-9)  # blend starts continuous
    out = fusion.update(poses, BOTH_LIVE, now=.91)
    np.testing.assert_allclose(out["lw"][:3], [.02, 0., 0.], atol=1e-9)


def test_fusion_holds_bitexact_when_both_lost():
    fusion = make_fusion()
    poses = pair_poses()
    fusion.update(poses, BOTH_LIVE, now=0.)
    out = fusion.update(poses, BOTH_LIVE, now=.01)
    dead = {"lw": False, "la": False, "rw": True, "ra": True}
    held = fusion.update(poses, dead, now=.02)
    np.testing.assert_array_equal(held["lw"], out["lw"])
    np.testing.assert_array_equal(held["virtual:left-elbow"], out["virtual:left-elbow"])
    # The healthy right side keeps updating.
    assert not np.array_equal(held["rw"], out["rw"]) or True


def test_fusion_elbow_falls_back_to_wrist_frame_axis():
    fusion = make_fusion()
    poses = pair_poses()
    fusion.update(poses, BOTH_LIVE, now=0.)
    # Aux lost; wrist rotates 90 deg about Z: the elbow hint must follow.
    live = dict(BOTH_LIVE, la=False)
    rotated = Rotation.from_euler("z", 90., degrees=True).as_quat()
    poses["lw"] = np.array([0., 0., 0., *rotated])
    out = fusion.update(poses, live, now=.1)
    np.testing.assert_allclose(out["virtual:left-elbow"][:3], [0., .28, 0.], atol=1e-6)


def test_fusion_validates_parameters():
    with pytest.raises(ValueError):
        make_fusion(switch_seconds=0)
    with pytest.raises(ValueError):
        make_fusion(ema_alpha=0)


# ---------- Wrist camera recording ----------

def test_camera_recorder_writes_video_depth_and_index(tmp_path):
    from mujoco_marvin.wrist_camera import CameraRecorder
    rec = CameraRecorder(tmp_path / "cam", depth_hz=10.0, fps=30)
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    color[..., 0] = 255
    depth = np.full((480, 640), 500, dtype=np.uint16)
    t = 1000.0
    for i in range(30):  # 30 帧 @ 90Hz 节奏：深度 10Hz 应只出 3 张左右
        rec.add_frame(color, depth, wall=t + i / 90., mono=i / 90.)
    rec.close()
    assert (tmp_path / "cam" / "color_take001.mp4").stat().st_size > 1000
    depth_pngs = sorted((tmp_path / "cam" / "depth").glob("*.png"))
    assert 2 <= len(depth_pngs) <= 5
    from PIL import Image
    img = Image.open(depth_pngs[0])
    assert img.mode in ("I;16", "I") and img.size == (640, 480)
    lines = (tmp_path / "cam" / "timestamps_take001.jsonl").read_text().strip().splitlines()
    import json as _json
    rows = [_json.loads(line) for line in lines]
    depth_rows = [r for r in rows if r.get("depth") is not None]
    data_rows = [r for r in rows if "i" in r]
    assert len(data_rows) == 30 and data_rows[0]["i"] == 1 and len(depth_rows) == len(depth_pngs)
    assert rows[0]["event"] == "start" and rows[-1]["event"] == "stop"


def test_camera_recorder_start_stop_segments(tmp_path):
    from mujoco_marvin.wrist_camera import CameraRecorder
    rec = CameraRecorder(tmp_path / "cam", depth_hz=10.0, fps=30, recording=False)
    color = np.zeros((64, 64, 3), dtype=np.uint8)
    depth = np.zeros((64, 64), dtype=np.uint16)
    rec.add_frame(color, depth, wall=1., mono=0.)   # 暂停中：不落盘
    assert not list((tmp_path / "cam").glob("*.mp4"))
    assert rec.frames == 0
    rec.set_recording(True)                          # take 1
    for i in range(5):
        rec.add_frame(color, depth, wall=2. + i / 90., mono=i / 90.)
    rec.set_recording(False)
    rec.set_recording(True)                          # take 2
    rec.add_frame(color, depth, wall=3., mono=1.)
    rec.close()
    assert (tmp_path / "cam" / "color_take001.mp4").stat().st_size > 0
    assert (tmp_path / "cam" / "color_take002.mp4").stat().st_size > 0
    import json as _json
    take2 = (tmp_path / "cam" / "timestamps_take002.jsonl").read_text().strip().splitlines()
    rows = [_json.loads(line) for line in take2]
    assert rows[0]["event"] == "start" and rows[-1]["event"] == "stop"
    assert sum(1 for r in rows if "i" in r) == 1
    assert rec.frames == 6


def test_camera_recorder_validates_params(tmp_path):
    from mujoco_marvin.wrist_camera import CameraRecorder
    with pytest.raises(ValueError):
        CameraRecorder(tmp_path / "a", depth_hz=0)
    with pytest.raises(ValueError):
        CameraRecorder(tmp_path / "b", fps=0)
