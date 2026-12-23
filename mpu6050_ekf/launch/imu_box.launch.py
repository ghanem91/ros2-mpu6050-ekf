"""Start the existing MPU6050 station, the EKF and the original blue box."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = 'mpu6050_ekf'
    share = Path(get_package_share_directory(package))
    model = (share / 'urdf' / 'imu_box.urdf').read_text(encoding='utf-8')
    config = share / 'rviz' / 'imu_box.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('start_station', default_value='true',
                              description='Set false for a running station or bag playback.'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Set false on a headless computer.'),
        Node(package=package, executable='imu_station', output='screen',
             parameters=[{'port': ParameterValue(LaunchConfiguration('port'), value_type=str)}],
             condition=IfCondition(LaunchConfiguration('start_station'))),
        Node(package=package, executable='imu_box_ekf', output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[{
                 'robot_description': ParameterValue(model, value_type=str)
             }]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(config)],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
