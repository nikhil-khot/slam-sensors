"""Gazebo Fortress world + custom TurtleBot3 Waffle + ROS 2 bridge (+ optional RViz2).

Examples:
  ros2 launch tb3_slam_sim sim.launch.py                         # Gazebo GUI + RViz2
  ros2 launch tb3_slam_sim sim.launch.py gui:=false rviz:=false  # headless (official recordings)
  ros2 launch tb3_slam_sim sim.launch.py cpu_render:=false       # sensors on the GPU (native Linux only, see below)

Rendering: the Gazebo server (physics + sensors) renders its sensors on the CPU by default. Under WSL2 the
GPU driver only offers OpenGL 4.1: with it, Fortress's lidar returns the minimum range on every beam and the
newer ogre2 engine crashes. CPU rendering gives correct data everywhere (~0.9x real time on a laptop; the
data is unaffected because everything runs on simulation time). The Gazebo window stays on the GPU.

Topics (ROS side): /clock /cmd_vel /odom /ground_truth /joint_states /imu /scan
                   /camera/image_raw /camera/camera_info /camera/depth/image_raw /camera/depth/camera_info
The odom -> base_footprint TF is NOT published by Gazebo. `odom_tf:=true` (default) publishes it from
/odom for live viewing; configurations supply their own on replay.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_share = get_package_share_directory('tb3_slam_sim')
    desc_share = get_package_share_directory('tb3_slam_description')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    odom_tf = LaunchConfiguration('odom_tf')
    engine = LaunchConfiguration('render_engine')
    cpu_render = LaunchConfiguration('cpu_render')

    world_file = PathJoinSubstitution([sim_share, 'worlds', [world, '.sdf']])
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc_share, 'urdf', 'waffle_slam.urdf.xacro')]),
        value_type=str)

    # Server: physics + sensors (sensors rendered on the CPU unless cpu_render:=false)
    gazebo_server = ExecuteProcess(
        cmd=['ign', 'gazebo', '-s', '-r', '--render-engine-server', engine, world_file],
        additional_env={'LIBGL_ALWAYS_SOFTWARE':
                        PythonExpression(["'1' if '", cpu_render, "' == 'true' else '0'"])},
        output='screen')
    # Window: visual only, connects to the server, rendered on the GPU
    gazebo_gui = ExecuteProcess(
        cmd=['ign', 'gazebo', '-g', '--render-engine-gui', engine],
        output='screen', condition=IfCondition(gui))

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'waffle',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.01',
                   '-Y', LaunchConfiguration('yaw')])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(sim_share, 'config', 'bridge.yaml'),
                     'use_sim_time': True}])

    odom_to_tf = Node(
        package='tb3_slam_sim', executable='odom_to_tf.py', output='screen',
        parameters=[{'use_sim_time': True}], condition=IfCondition(odom_tf))

    rviz2 = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(sim_share, 'rviz', 'sim.rviz')],
        parameters=[{'use_sim_time': True}], condition=IfCondition(rviz))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='test_room',
                              description='World file in tb3_slam_sim/worlds, without .sdf'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='Publish odom->base_footprint TF from /odom (live viewing)'),
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='ogre (default, works everywhere incl. WSL2) or ogre2'),
        DeclareLaunchArgument('cpu_render', default_value='true',
                              description='Render sensors on the CPU (required under WSL2 for a correct lidar)'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gazebo_server, gazebo_gui, robot_state_publisher, spawn, bridge, odom_to_tf, rviz2,
    ])
