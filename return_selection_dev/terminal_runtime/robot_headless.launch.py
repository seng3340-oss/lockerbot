"""Explicit real-arm bringup from existing Doosan packages, without RViz/camera/gripper.

This starts the manufacturer hardware/controller and may obtain robot control.
It is not a read-only status probe or a camera-to-robot calibration.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description = Path(get_package_share_directory('dsr_description2'))
    controller = Path(get_package_share_directory('dsr_controller2'))
    namespace = LaunchConfiguration('namespace')
    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', str(description / 'xacro/m0609.urdf.xacro'),
        ' host:=', LaunchConfiguration('host'), ' port:=12345 mode:=real model:=m0609',
        ' rt_host:=127.0.0.1 update_rate:=100',
    ]), value_type=str)
    manager = Node(package='controller_manager', executable='ros2_control_node',
        namespace=namespace, output='screen', parameters=[
            {'robot_description': robot_description, 'update_rate': 100},
            str(controller / 'config/dsr_controller2.yaml'),
        ])
    broadcaster = Node(package='controller_manager', executable='spawner',
        namespace=namespace, output='screen',
        arguments=['joint_state_broadcaster', '-c', 'controller_manager'])
    spawner = Node(package='controller_manager', executable='spawner',
        namespace=namespace, output='screen',
        arguments=['dsr_controller2', '-c', 'controller_manager'])
    return LaunchDescription([
        DeclareLaunchArgument('host', description='Actual robot controller IP; no default'),
        DeclareLaunchArgument('namespace', default_value='dsr01'),
        manager,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, output='screen',
             parameters=[{'robot_description': robot_description}]),
        broadcaster,
        RegisterEventHandler(OnProcessExit(target_action=broadcaster, on_exit=[spawner])),
    ])
