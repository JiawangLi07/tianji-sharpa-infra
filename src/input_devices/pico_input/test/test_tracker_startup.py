"""Startup regressions; no hardware, ROS graph, or robot connection required."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from pico_input.data_source import HeadsetData, TrackerData
from pico_input.incremental_controller import IncrementalController
from pico_input.pico_input_node import PicoInputNode, _TRACKER_SLOTS, _tianji_config
from pico_input import xrobotoolkit_client as client


class FakeTime:
    def __init__(self, seconds):
        self.nanoseconds = int(seconds * 1e9)

    def __sub__(self, other):
        return FakeTime((self.nanoseconds - other.nanoseconds) / 1e9)


@pytest.fixture
def node():
    # Exercise the real callbacks and controller without constructing a ROS node.
    result = object.__new__(PicoInputNode)
    result.sn_to_role = {f'SN{i}': role for i, role in enumerate(_TRACKER_SLOTS.values())}
    result.controller = IncrementalController(_tianji_config)
    result.auto_init_delay = 5.0
    result.init_start_time = None
    result._waiting_for_device = True
    result._no_data_count = 0
    result._last_warn_time = None
    result._warn_interval = 5.0
    result.get_clock = Mock(return_value=SimpleNamespace(now=lambda: FakeTime(0)))
    result.get_logger = Mock(return_value=Mock())
    result.data_source = Mock()
    result.data_source.is_available.return_value = True
    result.data_source.get_headset_pose.return_value = None
    result.data_source.get_tracker_data.return_value = []
    result._process_trackers = Mock()
    return result


def trackers(node):
    return [TrackerData(
        position=np.array([0.1 * i, 0.2, 0.3]),
        orientation=np.array([0.0, 0.0, 0.0, 1.0]),
        serial_number=sn,
        is_valid=True,
        timestamp=0,
    ) for i, sn in enumerate(node.sn_to_role)]


def tick(node, seconds):
    node.get_clock.return_value.now = lambda: FakeTime(seconds)
    node._publish_callback()


def test_headset_arriving_before_trackers_does_not_commit_empty_init(node):
    node.data_source.get_headset_pose.return_value = HeadsetData(
        position=np.zeros(3), orientation=np.array([0, 0, 0, 1]), is_valid=True,
        timestamp=0,
    )
    tick(node, 0)
    tick(node, 10)
    assert not node.controller.initialized
    assert node.init_start_time is None
    node._process_trackers.assert_not_called()


def test_late_motion_trackers_initialize_and_control_without_hmd(node):
    tick(node, 0)
    node.data_source.get_tracker_data.return_value = trackers(node)
    tick(node, 10)
    assert not node.controller.initialized
    tick(node, 15)
    assert node.controller.initialized
    assert set(node.controller.init_tracker_poses) == set(node.sn_to_role.values())
    node._process_trackers.assert_called_once()
    wrist = node.data_source.get_tracker_data.return_value[0]
    pos, quat = node.controller.compute_target_pose(wrist.to_pose_array(), 'pico_left_wrist')
    assert pos is not None and quat is not None
    assert node.controller.init_hmd_pose is None


@pytest.mark.parametrize('problem', ['missing', 'invalid', 'wrong_sn'])
def test_incomplete_trackers_reset_delay_and_reject_manual_init(node, problem):
    complete = trackers(node)
    node.data_source.get_tracker_data.return_value = complete
    tick(node, 0)
    incomplete = trackers(node)
    if problem == 'missing':
        incomplete.pop()
    elif problem == 'invalid':
        incomplete[-1].is_valid = False
    else:
        incomplete[-1].serial_number = 'unconfigured'
    node.data_source.get_tracker_data.return_value = incomplete
    tick(node, 4)
    response = node._init_callback(None, SimpleNamespace())
    assert not response.success
    assert 'pico_right_arm' in response.message
    assert node.init_start_time is None
    assert not node.controller.initialized
    node.data_source.get_tracker_data.return_value = complete
    tick(node, 6)
    tick(node, 10)
    assert not node.controller.initialized
    tick(node, 11)
    assert node.controller.initialized


def test_manual_init_without_hmd_succeeds_with_all_trackers(node):
    node.data_source.get_tracker_data.return_value = trackers(node)
    response = node._init_callback(None, SimpleNamespace())
    assert response.success
    assert len(node.controller.init_tracker_poses) == 4


def test_empty_manual_init_does_not_claim_success(node):
    response = node._init_callback(None, SimpleNamespace())
    assert not response.success
    assert 'Motion Tracking' in response.message
    assert not node.controller.initialized


def test_sdk_can_retry_after_failed_initialization_and_closes_once(monkeypatch):
    sdk = Mock()
    sdk.init.side_effect = [RuntimeError('not ready'), None]
    monkeypatch.setattr(client, 'xrt', sdk, raising=False)
    monkeypatch.setattr(client, '_USE_PYBIND', True)
    monkeypatch.setattr(client, '_client', None)
    assert not client.init()
    assert client.init()
    assert client.init()
    assert sdk.init.call_count == 2
    client.close()
    client.close()
    sdk.close.assert_called_once()
