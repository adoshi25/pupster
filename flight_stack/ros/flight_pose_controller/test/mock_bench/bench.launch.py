"""Mock bench for flight_pose_controller: controller_manager on mock hardware, no robot."""
import os
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
URDF = (HERE / "pupper_mock.urdf").read_text()
REAL_PARAMS = os.environ["FLIGHT_POSE_PARAMS"]  # the real config/flight_pose_controller.yaml


def generate_launch_description():
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": URDF}], output="log"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[str(HERE / "controllers.yaml"), REAL_PARAMS], output="both"),
    ])
