"""Wuji Hand drivers only, consuming the unified Body bridge's commands."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from wuji_teleop_bringup.hand_defaults import (
    LEFT_HAND_SERIAL, RIGHT_HAND_SERIAL, DRIVER_PUBLISH_RATE,
    DRIVER_FILTER_CUTOFF_FREQ, DRIVER_DIAGNOSTICS_RATE,
)


def generate_launch_description():
    actions = [DeclareLaunchArgument("left_serial", default_value=LEFT_HAND_SERIAL),
               DeclareLaunchArgument("right_serial", default_value=RIGHT_HAND_SERIAL)]
    for side in ("left", "right"):
        actions.append(Node(
            package="wujihand_driver", executable="wujihand_driver_node",
            name="wujihand_driver", namespace=f"{side}_hand", output="screen",
            parameters=[{
                "serial_number": ParameterValue(LaunchConfiguration(f"{side}_serial"), value_type=str),
                "hand_side": side, "name_by_handedness": False,
                "publish_rate": DRIVER_PUBLISH_RATE,
                "filter_cutoff_freq": DRIVER_FILTER_CUTOFF_FREQ,
                "diagnostics_rate": DRIVER_DIAGNOSTICS_RATE,
            }],
        ))
    return LaunchDescription(actions)
