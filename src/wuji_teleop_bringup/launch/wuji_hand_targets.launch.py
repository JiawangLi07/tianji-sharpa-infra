"""Glove retargeting only: no Wuji Hand drivers or hardware command topics."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # The existing controller reads the glove/manus choice from its YAML.
    # MANUS publishes through its separate driver; opt in explicitly here.
    return LaunchDescription([
        DeclareLaunchArgument("start_manus", default_value="false"),
        Node(package="manus_ros2", executable="manus_data_publisher", name="manus_data_publisher",
             output="screen", condition=IfCondition(LaunchConfiguration("start_manus"))),
        Node(package="controller", executable="wujihand_controller", name="wuji_hand_targets_left",
             arguments=["--side", "left", "--targets-only"], output="screen"),
        Node(package="controller", executable="wujihand_controller", name="wuji_hand_targets_right",
             arguments=["--side", "right", "--targets-only"], output="screen"),
    ])
