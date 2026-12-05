import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("robot_navigation_launch")
    default_ntrip_params = os.path.join(pkg_share, "config", "ntrip_client.yaml")

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_ntrip_params,
        description="Path to NTRIP client configuration YAML file"
    )

    ntrip_node = Node(
        package="ntrip_client",
        executable="ntrip_ros.py",
        name="ntrip_client",
        output="screen",
        emulate_tty=True,
        parameters=[LaunchConfiguration("params_file")],
        remappings=[
            ("rtcm", "/rtcm"),
            ("fix", "/gps/fix"),
            ("nmea", "/gps/nmea"),
        ],
        respawn=True,
        respawn_delay=2.0
    )

    return LaunchDescription([
        params_file_arg,
        ntrip_node
    ])
