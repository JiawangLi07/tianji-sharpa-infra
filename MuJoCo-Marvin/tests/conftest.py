"""Shared pytest fixtures and capability flags for the mujoco-marvin suite.

When the vendor dual-arm CAD is absent, the model directory points at a
small synthetic URDF in ``tests/data`` with the same
link/joint naming, so the kinematics/IK tests still run; tests that assert
geometry or mesh facts about the real CAD are skipped instead of failing.
"""

import os
from pathlib import Path

import pytest

from mujoco_marvin import robot_description as rd

_real_dir = Path(os.environ.get("MUJOCO_MARVIN_MODEL_DIR") or rd.DEFAULT_MODEL_DIR)
# The vendor model ships STL meshes; the synthetic stand-in does not. That
# distinguishes them regardless of which directory the model came from.
REAL_MODEL = ((_real_dir / "urdf" / "marvin_dual_arm.urdf").is_file()
              and (_real_dir / "meshes").is_dir())
if not REAL_MODEL:
    os.environ.setdefault(
        "MUJOCO_MARVIN_MODEL_DIR",
        str(Path(__file__).parent / "data" / "marvin_dual_arm"))


def _has_hands():
    from mujoco_marvin.teleop import hand_paths
    return all(hand_paths()["urdf"][side].exists() for side in ("left", "right"))


def _has_tianji_sdk():
    from mujoco_marvin.tianji_backend import resolve_sdk_dir
    try:
        directory = resolve_sdk_dir(None)
    except FileNotFoundError:
        return False
    return (directory / "fx_robot.py").is_file() and (directory / "structure_data.py").is_file()


HAS_HANDS = _has_hands()
HAS_TIANJI_SDK = _has_tianji_sdk()

requires_real_model = pytest.mark.skipif(
    not REAL_MODEL,
    reason="requires the vendor marvin_dual_arm model in assets/ (see assets/README.md)")
requires_hands = pytest.mark.skipif(
    not HAS_HANDS,
    reason="requires the Wuji hand description (WUJI_DESCRIPTION_DIR / assets/wuji-description)")
requires_tianji_sdk = pytest.mark.skipif(
    not HAS_TIANJI_SDK,
    reason="requires the Tianji vendor SDK (MARVIN_SDK_DIR / --sdk-dir / ./vendor)")


@pytest.fixture(scope="module")
def model():
    from mujoco_marvin import teleop
    return teleop.build_model()
