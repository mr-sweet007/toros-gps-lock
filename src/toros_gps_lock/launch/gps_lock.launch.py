import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("toros_gps_lock")
    params_file = os.path.join(pkg_share, "config", "gps_lock_params.yaml")

    return LaunchDescription([
        Node(
            package="toros_gps_lock",
            executable="gps_lock_ros2_node",
            name="gps_lock_node",
            output="screen",
            parameters=[params_file],
        )
    ])
