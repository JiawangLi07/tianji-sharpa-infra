"""Regressions for conflicting upper-arm trackers on the current URDF."""

import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from mujoco_marvin import teleop
from mujoco_marvin.tracking import ROBOT_TO_SIM, ROLES

from conftest import requires_real_model


def poses():
    return {r: np.array([0., 0., 0., 0., 0., 0., 1.]) for r in ROLES}


def controller(model, gain=.35):
    unit = teleop.MarvinTeleop(model, {r: r for r in ROLES}, ROBOT_TO_SIM, elbow_gain=gain)
    unit.accept(poses(), 1)
    return unit


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("delta", [[.15, 0, 0], [0, .15, 0], [0, -.15, 0]])
def test_conflicting_elbow_does_not_block_wrist_translation(model, side, delta):
    unit = controller(model)
    for i in range(65):
        sample = poses()
        sample[f"{side}_wrist"][:3] = np.array(delta) * min(i / 40, 1.)
        sample[f"{side}_arm"][:3] = np.array([-.2, .2, -.1]) * min(i / 40, 1.)
        unit.accept(sample, i + 2)
        previous = unit.command.copy()
        unit.step()
        assert np.max(np.abs(unit.command - previous)) <= math.radians(120) / 90 + 1e-10
    tcp = unit.site_ids[side]["tcp"]
    target_pos, target_rot, _ = unit.targets[side]
    actual_rot = Rotation.from_matrix(unit.data.site_xmat[tcp].reshape(3, 3))
    assert np.linalg.norm(target_pos - unit.data.site_xpos[tcp]) < .002
    assert (target_rot * actual_rot.inv()).magnitude() < math.radians(.5)


@requires_real_model
def test_elbow_can_move_with_wrist_held_and_can_be_disabled(model):
    """Elbow null-space authority depends on the real arm's redundancy
    distribution; the synthetic stand-in arm keeps the wrist pinned instead."""
    guided, disabled = controller(model), controller(model, gain=0.)
    side = "left"
    elbow = guided.site_ids[side]["elbow"]
    initial_elbow = guided.data.site_xpos[elbow].copy()
    for frame in range(2, 62):
        sample = poses()
        sample["left_arm"][:3] = [0., .15, 0.]
        for unit in (guided, disabled):
            unit.accept(sample, frame)
            unit.step()
    assert np.linalg.norm(guided.data.site_xpos[elbow] - initial_elbow) > .02
    np.testing.assert_allclose(disabled.command, disabled.home, atol=1e-8)
    tcp = guided.site_ids[side]["tcp"]
    assert np.linalg.norm(guided.data.site_xpos[tcp] - guided.targets[side][0]) < .002


def test_unreachable_targets_remain_bounded_and_finite(model):
    unit = controller(model)
    for frame in range(2, 62):
        sample = poses()
        sample["left_wrist"][:3] = [1., .6, .4]
        sample["right_wrist"][:3] = [1., -.6, .4]
        sample["left_arm"][:3] = [-.5, -.8, .4]
        sample["right_arm"][:3] = [-.5, .8, .4]
        unit.accept(sample, frame)
        previous = unit.command.copy()
        unit.step()
        assert np.isfinite(unit.command).all()
        assert np.max(np.abs(unit.command - previous)) <= math.radians(120) / 90 + 1e-10
        for side in ("left", "right"):
            q = unit.command[unit.qpos_ids[side]]
            limits = model.jnt_range[unit.joint_ids[side]]
            assert np.all(q >= limits[:, 0] - 1e-10)
            assert np.all(q <= limits[:, 1] + 1e-10)


@requires_real_model
def test_selected_home_retains_joint_margin_during_combined_continuous_motion(model):
    """Continuous-motion joint margin is a regression bound for the vendor
    URDF/home combination; the synthetic arm reaches its J4 limit on this
    trajectory and is skipped when the real CAD is absent."""
    from mujoco_marvin.home_pose_study import continuous_case
    from mujoco_marvin.robot_description import load_home_joints

    # This stream drove the former elbows_90 home into the J6 bound, even
    # with wrist-priority IK. Isolated Cartesian steps did not expose it.
    result = continuous_case(model, load_home_joints(), .35, samples=721)
    assert result['arm_samples_within_0_1_deg_of_limit'] == 0
    assert result['min_margin_deg'] > 3.
    assert result['max_error_mm'] < 5.
    assert result['max_error_deg'] < 2.
