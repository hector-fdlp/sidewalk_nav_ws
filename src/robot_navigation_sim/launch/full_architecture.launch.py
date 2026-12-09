import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('robot_navigation_sim')
    urdf_path = os.path.join(pkg_share, 'urdf', 'robot.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    return LaunchDescription([
        # Robot State Publisher (TF2 static frames from URDF)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),

        # Sensors (robot_sensors_sim)
        Node(
            package='robot_sensors_sim',
            executable='lidar_node',
            name='lidar_node',
            output='screen',
        ),
        Node(
            package='robot_sensors_sim',
            executable='gnss_node',
            name='gnss_node',
            output='screen',
        ),
        Node(
            package='robot_sensors_sim',
            executable='imu_node',
            name='imu_node',
            output='screen',
        ),
        Node(
            package='robot_sensors_sim',
            executable='wheel_encoders_node',
            name='wheel_encoders_node',
            output='screen',
        ),
        Node(
            package='robot_sensors_sim',
            executable='camera_3d_node',
            name='camera_3d_node',
            output='screen',
            parameters=[{'publish_raw_pointcloud': False}], # True for debugging purposes
        ),

        # Semantic Perception (robot_perception_sim)
        Node(
            package='robot_perception_sim',
            executable='camera_segmentation_node',
            name='camera_segmentation_node',
            output='screen',
        ),
        Node(
            package='robot_perception_sim',
            executable='semantic_pointcloud_node',
            name='semantic_pointcloud_node',
            output='screen',
        ),

        # Localization & Navigation (robot_navigation_sim)
        Node(
            package='robot_navigation_sim',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
        ),
        Node(
            package='robot_navigation_sim',
            executable='ekf_local_node',
            name='ekf_local_node',
            output='screen',
        ),
        Node(
            package='robot_navigation_sim',
            executable='ekf_global_node',
            name='ekf_global_node',
            output='screen',
        ),
        Node(
            package='robot_navigation_sim',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
        ),
        Node(
            package='robot_navigation_sim',
            executable='planner_server',
            name='planner_server',
            output='screen',
        ),
        Node(
            package='robot_navigation_sim',
            executable='controller_server',
            name='controller_server',
            output='screen',
        ),
    ])
