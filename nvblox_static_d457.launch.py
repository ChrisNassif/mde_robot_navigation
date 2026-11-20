"""Depth-only, stationary RealSense D457 -> Nvblox mapping test.

This is a repository-ready reconstruction of the configuration used on the
Jetson during the November 2026 live mapping test. The camera driver, static
odom -> camera_link TF, and Foxglove Bridge run in separate terminals.

NOTE: This file is not a copy of the original ~/nvblox_static_d457.launch.py
from the Jetson. Compare with that file before replacing it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    base_config = os.path.join(
        get_package_share_directory('nvblox_examples_bringup'),
        'config', 'nvblox', 'nvblox_base.yaml'
    )

    nvblox_node = ComposableNode(
        package='nvblox_ros',
        plugin='nvblox::NvbloxNode',
        name='nvblox_node',
        parameters=[
            base_config,
            {
                # Resolution of Nvblox TSDF voxels, in meters (0.05 = 5 cm).
                'voxel_size': 0.05,
                'global_frame': 'odom',
                'use_tf_transforms': True,
                'use_depth': True,
                'use_color': False,
                'input_qos': 'SENSOR_DATA',
                'mapping_type': 'static_tsdf',
                # Keep the map in this stationary-camera experiment.
                'map_clearing_radius_m': -1.0,
                'map_clearing_frame_id': 'camera_link',
                'esdf_slice_bounds_visualization_attachment_frame_id': 'camera_link',
                'workspace_height_bounds_visualization_attachment_frame_id': 'camera_link',
                'publish_layer_rate_hz': 2.0,
            },
        ],
        remappings=[
            ('camera_0/depth/image', '/camera/camera/depth/image_rect_raw'),
            ('camera_0/depth/camera_info', '/camera/camera/depth/camera_info'),
        ],
    )

    container = ComposableNodeContainer(
        name='nvblox_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[nvblox_node],
        output='screen',
    )

    return LaunchDescription([container])
