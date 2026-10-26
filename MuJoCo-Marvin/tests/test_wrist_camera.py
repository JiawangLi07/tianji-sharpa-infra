"""相机视图管理的关窗鲁棒性（无需显示器）。"""

import time
import types

import numpy as np
import pytest

from mujoco_marvin.wrist_camera import WristCamera, _CameraViewManager


class _Frame:
    def get_data(self):
        return np.zeros((2, 2), dtype=np.uint8)


class _Frames:
    def get_color_frame(self):
        return _Frame()

    def get_depth_frame(self):
        return _Frame()


class _Pipeline:
    def __init__(self, fail):
        self.fail = fail
        self.stopped = False

    def start(self, _config):
        pass

    def wait_for_frames(self, _timeout):
        if self.fail:
            raise RuntimeError("synthetic timeout")
        return _Frames()

    def stop(self):
        self.stopped = True


class _Config:
    def enable_device(self, _serial):
        pass

    def enable_stream(self, *_args):
        pass


def fake_realsense(monkeypatch, pipelines, usb="3.2"):
    device = types.SimpleNamespace(
        get_info=lambda key: "left-serial" if key == "serial" else usb)
    rs = types.SimpleNamespace(
        context=lambda: types.SimpleNamespace(query_devices=lambda: [device]),
        pipeline=lambda: pipelines[len([p for p in pipelines if p.stopped])],
        config=_Config,
        camera_info=types.SimpleNamespace(serial_number="serial", usb_type_descriptor="usb"),
        stream=types.SimpleNamespace(color="color", depth="depth"),
        format=types.SimpleNamespace(rgb8="rgb8", z16="z16"))
    monkeypatch.setitem(__import__("sys").modules, "pyrealsense2", rs)
    return rs


def test_camera_rebuilds_pipeline_after_frame_timeouts(monkeypatch):
    pipelines = [_Pipeline(fail=True), _Pipeline(fail=False)]
    fake_realsense(monkeypatch, pipelines)
    camera = WristCamera(serial="left-serial", live=False, role="wrist2")
    camera.start()
    deadline = time.monotonic() + 2.
    while camera.recoveries == 0 and time.monotonic() < deadline:
        time.sleep(.01)
    camera.stop()
    assert camera.recoveries == 1
    assert camera.frames > 0
    assert camera.frame_age() < 1.
    assert pipelines[0].stopped


def test_camera_rejects_usb2_before_recording(monkeypatch):
    fake_realsense(monkeypatch, [_Pipeline(fail=False)], usb="2.1")
    camera = WristCamera(serial="left-serial", live=False, role="wrist2")
    with pytest.raises(RuntimeError, match="USB 2.1"):
        camera.start()


class _DestroyedRoot:
    def destroy(self):
        raise RuntimeError("application has been destroyed")


def test_shutdown_tolerates_already_destroyed_root():
    view = _CameraViewManager()
    view._root = _DestroyedRoot()
    view.shutdown()
    assert view._root is None
    view.shutdown()  # 幂等


def test_closed_view_never_recreates_window():
    view = _CameraViewManager()
    view._cameras = [object()]
    view.shutdown()
    view.update()
    view.sync()
    assert view._root is None


def test_sync_error_only_closes_view():
    view = _CameraViewManager()
    view._cameras = [object()]  # _sync_views 缺 Tk 对象必然失败
    view._root = _DestroyedRoot()
    view.sync()  # 不抛异常，只关显示
    assert view._closed
    assert view._root is None
