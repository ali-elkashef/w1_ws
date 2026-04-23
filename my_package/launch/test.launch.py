import os
import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():
    package_dir = get_package_share_directory('my_package')

    static_tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera',
        arguments=['-0.027', '0', '0.165', '0', '0', '0', 'odom', 'camera_depth']
    )
    static_tf_map = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )


    static_tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'laser']
    )
    static_tf_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_link',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_link']
    )
    mini_mapper = Node(
        package='my_package',
        executable='mini_mapper',
    )

    return LaunchDescription([
        static_tf_map,
        mini_mapper,
        static_tf_camera,
        static_tf_base_link,
        static_tf_laser
        

    ])