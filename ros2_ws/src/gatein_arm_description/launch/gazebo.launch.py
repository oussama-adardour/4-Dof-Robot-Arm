"""
gazebo.launch.py — Launches GateIn 4-DOF Arm inside Gazebo (gz sim) with ros2_control
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('gatein_arm_description')
    urdf_file = os.path.join(pkg_share, 'urdf', 'gatein_4dof.urdf')
    world_file = os.path.join(pkg_share, 'worlds', 'peg_in_hole.world')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'gatein_4dof_arm', '-topic', 'robot_description'],
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    traj_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_trajectory_controller'],
        output='screen',
    )

    return LaunchDescription([gz_sim, rsp, spawn, jsb_spawner, traj_spawner])
