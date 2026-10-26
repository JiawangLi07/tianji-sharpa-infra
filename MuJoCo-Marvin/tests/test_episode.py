"""Episode manager tests: no hardware needed."""

import json
import subprocess
import sys
import time
import types

import numpy as np
import pytest

from mujoco_marvin.episode import EpisodeManager
from mujoco_marvin.wrist_camera import WristCamera
from mujoco_marvin import teleop


@pytest.fixture(autouse=True)
def no_hardware_autostart(monkeypatch):
    """默认不在测试里拉起真实 Pilot GUI 或连接 Sharpa。"""
    monkeypatch.setenv("SHARPA_PILOT_AUTO", "0")
    monkeypatch.setenv("SHARPA_JOINT_AUTO", "0")


def fake_cameras():
    cameras = [WristCamera(serial="a", recorder=None, live=False, role="wrist"),
               WristCamera(serial="b", recorder=None, live=False, role="main")]
    for camera in cameras:
        camera._last_frame_mono = time.monotonic()
    return cameras


def make_manager(tmp_path):
    manager = EpisodeManager()
    manager.configure(fake_cameras(), base_dir=tmp_path / "episodes")
    return manager


def test_episode_records_all_streams_and_manifest(tmp_path, model):
    manager = make_manager(tmp_path)
    controller = teleop.MarvinTeleop(model, {r: r for r in ("left_wrist", "right_wrist",
                                                           "left_arm", "right_arm")}, np.eye(3))
    color = np.zeros((64, 64, 3), dtype=np.uint8)
    depth = np.full((64, 64), 500, dtype=np.uint16)
    manager.toggle()  # start episode 0001
    for cam in manager._cameras:
        for i in range(4):
            cam.recorder.add_frame(color, depth, wall=100. + i / 30., mono=i / 30.)
    for i in range(3):
        manager.record_robot(controller, None, {"left_wrist": [0, 0, 0, 0, 0, 0, 1]}, i + 1)
    manager.toggle()  # stop
    episode = tmp_path / "episodes" / "episode_0001"
    assert (episode / "wrist" / "color_take001.mp4").stat().st_size > 0
    assert (episode / "main" / "color_take001.mp4").stat().st_size > 0
    import h5py
    with h5py.File(episode / "robot_states.h5", "r") as h5:
        assert h5["robot_state/pico_teleop/sys_time_ns"].shape[0] == 3
        assert "sim_tcp_left_pos" in h5["robot_state/pico_teleop"]
        assert "real_left_deg" not in h5["robot_state/pico_teleop"]  # robot=None 时不写真机通道
    manifest = json.loads((episode / "manifest.json").read_text())
    assert manifest["episode"] == 1
    assert manifest["robot_rows"] == 3
    assert manifest["cameras"]["wrist"]["frames"] == 4
    # 停止后不再接受任何数据
    manager.record_robot(controller, None, {"left_wrist": [0, 0, 0, 0, 0, 0, 1]}, 4)
    assert manager._robot_rows == 3
    for cam in manager._cameras:
        assert cam.recorder is None


def test_episode_numbers_increment(tmp_path):
    manager = make_manager(tmp_path)
    manager.toggle()
    manager.toggle()
    manager.toggle()
    manager.toggle()
    assert (tmp_path / "episodes" / "episode_0001" / "manifest.json").is_file()
    assert (tmp_path / "episodes" / "episode_0002" / "manifest.json").is_file()


def test_episode_refuses_to_start_with_stale_camera(tmp_path, capsys):
    manager = make_manager(tmp_path)
    manager._cameras[1]._last_frame_mono = time.monotonic() - 2.
    assert manager.toggle() is False
    assert not manager.recording
    assert not (tmp_path / "episodes").exists()
    assert "main 无新帧" in capsys.readouterr().out


def test_episode_without_tactile_decoder_is_harmless(tmp_path, monkeypatch):
    monkeypatch.setenv("SHARPA_HAPTIC_PY", "/nonexistent/nope.py")
    manager = make_manager(tmp_path)
    manager.toggle()
    manager.toggle()
    assert (tmp_path / "episodes" / "episode_0001" / "manifest.json").is_file()
    manager.close()


def pilot_test_setup(tmp_path, monkeypatch, pgrep_returncode):
    monkeypatch.setenv("SHARPA_PILOT_AUTO", "1")
    binary = tmp_path / "sharpa-pilot"
    binary.touch()
    monkeypatch.setenv("SHARPA_PILOT_BIN", str(binary))
    launched = []
    monkeypatch.setattr(subprocess, "run",
                        lambda *a, **k: types.SimpleNamespace(returncode=pgrep_returncode))
    monkeypatch.setattr(subprocess, "Popen",
                        lambda cmd, **kw: launched.append((cmd, kw)))
    return launched


def test_recording_autostarts_pilot_when_not_running(tmp_path, monkeypatch):
    launched = pilot_test_setup(tmp_path, monkeypatch, pgrep_returncode=1)
    manager = make_manager(tmp_path)
    manager.toggle()
    manager.toggle()
    assert len(launched) == 1
    cmd, kwargs = launched[0]
    assert cmd == [str(tmp_path / "sharpa-pilot")]
    assert kwargs["start_new_session"] is True
    assert "DISPLAY" in kwargs["env"]


def test_recording_does_not_relaunch_running_pilot(tmp_path, monkeypatch):
    launched = pilot_test_setup(tmp_path, monkeypatch, pgrep_returncode=0)
    manager = make_manager(tmp_path)
    manager.toggle()
    manager.toggle()
    assert launched == []


def test_pilot_autostart_disabled(tmp_path, monkeypatch):
    pilot_test_setup(tmp_path, monkeypatch, pgrep_returncode=1)
    monkeypatch.setenv("SHARPA_PILOT_AUTO", "0")

    def forbidden(*a, **k):
        raise AssertionError("autostart disabled: no subprocess calls allowed")

    monkeypatch.setattr(subprocess, "run", forbidden)
    monkeypatch.setattr(subprocess, "Popen", forbidden)
    manager = make_manager(tmp_path)
    manager.toggle()
    manager.toggle()
    assert (tmp_path / "episodes" / "episode_0001" / "manifest.json").is_file()


@pytest.mark.parametrize("configured", [True, False])
def test_tactile_rows_labeled_by_key_side(tmp_path, monkeypatch, configured):
    for side in ("LEFT", "RIGHT"):
        if configured:
            monkeypatch.setenv(f"SHARPA_{side}_SN", f"FAKE-{side}")
        else:
            monkeypatch.delenv(f"SHARPA_{side}_SN", raising=False)
    fake = tmp_path / "fake_haptic.py"
    fake.write_text(
        'TOUCH_KEY = {"10019": ("left", 0), "10009": ("right", 0)}\n'
        'FINGERS = ("thumb", "index", "middle", "ring", "pinky")\n'
        'def decode_tactile(msg):\n'
        '    return msg.decode(), "UNRELIABLE-SERIAL", (1.0, 2.0, 3.0)\n')
    monkeypatch.setenv("SHARPA_HAPTIC_PY", str(fake))
    manager = make_manager(tmp_path)
    manager.toggle()
    manager._record_tactile_message(b"10019")
    manager._record_tactile_message(b"10009")
    manager._record_tactile_message(b"99999")  # 未知键丢弃
    manager.toggle()
    manager.close()
    import h5py
    with h5py.File(tmp_path / "episodes" / "episode_0001" / "robot_states.h5", "r") as h5:
        groups = h5["robot_state/sharpa_tactile"]
        assert set(groups.keys()) == {"10019", "10009"}
        left, right = groups["10019"], groups["10009"]
        assert left["side"][0] == b"left" and left["finger"][0] == b"thumb"
        assert left["serial"][0] == (b"FAKE-LEFT" if configured else b"unknown")
        assert right["side"][0] == b"right"
        assert right["serial"][0] == (b"FAKE-RIGHT" if configured else b"unknown")
        assert list(left["force"][0]) == [1.0, 2.0, 3.0]
        assert list(left.attrs["field_order"]) == ["sys_time_ns", "force", "serial",
                                                   "side", "finger"]
    manifest = json.loads((tmp_path / "episodes" / "episode_0001" / "manifest.json").read_text())
    assert manifest["tactile_rows"] == 2


def test_sharpa_joint_feedback_recorded_in_radians(tmp_path, monkeypatch):
    serials = {"left": "FAKE-LEFT", "right": "FAKE-RIGHT"}
    for side, serial in serials.items():
        monkeypatch.setenv(f"SHARPA_{side.upper()}_SN", serial)
    fake_manager = types.SimpleNamespace(disconnected=False)

    class FakeHand:
        def __init__(self, side):
            self.side = side

        def get_joint_position_degree(self):
            offset = 0. if self.side == "left" else 30.
            return types.SimpleNamespace(code=0), np.arange(22) + offset

    fake_manager.get_all_device_sn = lambda: list(serials.values())
    fake_manager.connect = lambda serial: FakeHand(
        next(side for side, value in serials.items() if value == serial))

    def disconnect_all():
        fake_manager.disconnected = True

    fake_manager.disconnect_all = disconnect_all
    fake_sdk = types.SimpleNamespace(SharpaWaveManager=types.SimpleNamespace(
        get_instance=lambda: fake_manager))
    monkeypatch.setitem(sys.modules, "sharpa", fake_sdk)
    monkeypatch.setenv("SHARPA_JOINT_AUTO", "1")
    manager = make_manager(tmp_path)
    try:
        assert manager.toggle()
        deadline = time.monotonic() + 2
        while manager._joint_rows < 3 and time.monotonic() < deadline:
            time.sleep(.01)
        assert manager._joint_rows >= 3
        manager.toggle()
        assert not manager.recording
    finally:
        manager.close()
    assert fake_manager.disconnected

    import h5py
    episode = tmp_path / "episodes" / "episode_0001"
    with h5py.File(episode / "robot_states.h5", "r") as h5:
        joints = h5["robot_state/sharpa_joints"]
        count = joints["sys_time_ns"].shape[0]
        assert count >= 3
        assert np.issubdtype(joints["sys_time_ns"].dtype, np.integer)
        assert joints["left_rad"].shape == (count, 22)
        assert joints["right_rad"].shape == (count, 22)
        np.testing.assert_allclose(joints["left_rad"][0], np.deg2rad(np.arange(22)), rtol=1e-6)
        np.testing.assert_allclose(joints["right_rad"][0],
                                   np.deg2rad(np.arange(22) + 30), rtol=1e-6)
    manifest = json.loads((episode / "manifest.json").read_text())
    assert manifest["sharpa_joint_rows"] == count
