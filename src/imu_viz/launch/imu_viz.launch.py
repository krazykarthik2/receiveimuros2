import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_path = get_package_share_directory('imu_viz')
    urdf_file = os.path.join(pkg_path, 'urdf', 'imu.urdf.xacro')
    robot_description_config = xacro.process_file(urdf_file)
    params = {'robot_description': robot_description_config.toxml()}

    return LaunchDescription([
        # 1. Micro-ROS Agent
        Node(
            package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
            arguments=['serial', '--dev', '/dev/ttyUSB0'], output='screen'
        ),

        # 2. Unified State Estimator (Formal Python Implementation)
        Node(
            package='imu_viz', executable='imu_to_odom.py', name='imu_to_odom', output='screen'
        ),

        # 3. Robot State Publisher
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='both', parameters=[params]
        ),

        # 4. Joint State Publisher
        Node(
            package='joint_state_publisher', executable='joint_state_publisher', name='joint_state_publisher'
        ),

        # 5. RViz2
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', os.path.join(pkg_path, 'rviz', 'imu_view.rviz')], output='screen'
        )
    ])
