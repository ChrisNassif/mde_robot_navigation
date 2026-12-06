import os

import launch
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import AnyLaunchDescriptionSource



def generate_launch_description():
    realsense_camera_node = ComposableNode(
        name='camera',
        namespace='',
        package='realsense2_camera',
        plugin='realsense2_camera::RealSenseNodeFactory',
        extra_arguments=[
            {'use_intra_process_comms': True}
        ],
        parameters=[{
            'enable_infra1': True,
            'enable_infra2': True,
            'enable_color': False,
            'enable_depth': True,
            'depth_module.emitter_enabled': 0,
            'depth_module.infra_profile': '640,360,60',
            'depth_module.depth_profile': '640,360,60',
            'depth_module.profile': '640,360,60',  # For backwards compatibility
            'enable_gyro': True,
            'enable_accel': True,
            'gyro_fps': 200,
            'accel_fps': 200,  # set to 250 for rs d435i
            'unite_imu_method': 2
        }],
    )

    visual_slam_node = ComposableNode(
        name='visual_slam_node',
        package='isaac_ros_visual_slam',
        plugin='nvidia::isaac_ros::visual_slam::VisualSlamNode',
        extra_arguments=[
            {'use_intra_process_comms': True}
        ],
        parameters=[{
            'enable_image_denoising': False,
            'rectified_images': True,
            'tracking_mode': 1,  # VIO mode (IMU fusion)
            'gyro_noise_density': 0.000244,
            'gyro_random_walk': 0.000019393,
            'accel_noise_density': 0.001862,
            'accel_random_walk': 0.003,
            'calibration_frequency': 200.0,
            'image_jitter_threshold_ms': 19.00,
            'base_frame': 'camera_link',
            'publish_odom_to_base_tf': True,
            'publish_map_to_odom_tf': True,
            'imu_frame': 'camera_gyro_optical_frame',
            'enable_slam_visualization': True,
            'enable_landmarks_view': True,
            'enable_observations_view': True,
            'camera_optical_frames': [
                'camera_infra1_optical_frame',
                'camera_infra2_optical_frame',
            ],
        }],
        remappings=[
            ('visual_slam/image_0', 'camera/infra1/image_rect_raw'),
            ('visual_slam/camera_info_0', 'camera/infra1/camera_info'),
            ('visual_slam/image_1', 'camera/infra2/image_rect_raw'),
            ('visual_slam/camera_info_1', 'camera/infra2/camera_info'),
            ('visual_slam/imu', 'camera/imu'),
        ],
    )

    share = get_package_share_directory('nvblox_examples_bringup')
    base_config = os.path.join(share, 'config', 'nvblox', 'nvblox_base.yaml')

    nvblox = ComposableNode(
        package='nvblox_ros',
        plugin='nvblox::NvbloxNode',
        name='nvblox_node',
        extra_arguments=[
            {'use_intra_process_comms': True}
        ],
        parameters=[
            base_config,
            {
                #'decay_tsdf_rate_hz': 0.01,
                'voxel_size': 0.05,
                'global_frame': 'odom',
                'use_tf_transforms': True,
                'use_depth': True,
                'use_color': False,
                'input_qos': 'SENSOR_DATA',
                'mapping_type': 'static_tsdf',
                'map_clearing_radius_m': -1.0,
                'map_clearing_frame_id': 'camera_link',
                'esdf_slice_bounds_visualization_attachment_frame_id': 'camera_link',
                'workspace_height_bounds_visualization_attachment_frame_id': 'camera_link',
                'publish_layer_rate_hz': 2.0,
            },
        ],
        remappings=[
            (
                'camera_0/depth/image',
                '/camera/depth/image_rect_raw'
            ),
            (
                'camera_0/depth/camera_info',
                '/camera/depth/camera_info'
            ),
        ],
    )

    mapping_container = ComposableNodeContainer(
        name='mapping_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[realsense_camera_node, visual_slam_node, nvblox],
        output='screen',
    )

    foxglove_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('foxglove_bridge'),
                'launch',
                'foxglove_bridge_launch.xml',
            )
        ),
        launch_arguments={
            'address': '0.0.0.0',
            'port': '8765',
        }.items(),
    )

    return launch.LaunchDescription([mapping_container, foxglove_launch])
