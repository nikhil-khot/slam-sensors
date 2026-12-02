"""Replay one official bag through one configuration's SLAM (pipeline steps 2-4, Implementation Proposal 4).

  ros2 launch Code/pipeline/launch/replay.launch.py bag:=$HOME/bags/official/static out:=$HOME/results/static_A_s0

Usually started by Code/pipeline/run_condition.sh. Runs, on the bag's clock:
  robot_state_publisher (our Waffle, for the static sensor transforms)
  + the configuration's odometry as odom -> base_footprint TF   (Config A: raw wheel odometry /odom)
  + slam_toolbox in sync mode (Code/pipeline/config/slam_toolbox_sync.yaml, the same for A/B/D/F)
  + Code/evaluation/pose_recorder.py (traj_est/gt/odom.tum in `out`)
  + ros2 bag play --clock -r <rate>
When the bag ends: the map is saved to out/map.pgm + map.yaml and everything stops.
rviz:=true shows the map, the scan and the estimated (red) vs. true (green) path.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.abspath(__file__))
PIPELINE = os.path.dirname(HERE)
CODE = os.path.dirname(PIPELINE)
# Topics each configuration needs from the bag (no /clock: `--clock` publishes the bag's own time instead).
TOPICS = {'A': ['/scan', '/odom', '/ground_truth']}


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    config, out, bag = arg('config').upper(), os.path.expanduser(arg('out')), os.path.expanduser(arg('bag'))
    if config not in TOPICS:
        raise RuntimeError(f'config {config} is not implemented yet (available: {", ".join(TOPICS)})')
    os.makedirs(out, exist_ok=True)
    sim_time = {'use_sim_time': True}
    xacro = os.path.join(get_package_share_directory('tb3_slam_description'), 'urdf', 'waffle_slam.urdf.xacro')

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[sim_time, {'robot_description': ParameterValue(Command(['xacro ', xacro]), value_type=str)}]),
        # Config A: the raw wheel odometry is the odometry SLAM gets.
        Node(package='tb3_slam_sim', executable='odom_to_tf.py', output='log',
             parameters=[sim_time, {'odom_topic': '/odom'}]),
        Node(package='slam_toolbox', executable='sync_slam_toolbox_node', name='slam_toolbox', output='log',
             parameters=[os.path.join(PIPELINE, 'config', 'slam_toolbox_sync.yaml')]),
        ExecuteProcess(cmd=['python3', os.path.join(CODE, 'evaluation', 'pose_recorder.py'), '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', f'out_dir:={out}'], output='screen'),
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(arg('rviz')),
             arguments=['-d', os.path.join(PIPELINE, 'config', 'replay.rviz')], parameters=[sim_time]),
    ]
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '-r', arg('rate'), '--topics'] + TOPICS[config],
                          output='screen')
    save_map = ExecuteProcess(cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', os.path.join(out, 'map'),
                                   '--ros-args', '-p', 'use_sim_time:=true'], output='screen')
    actions += [
        TimerAction(period=3.0, actions=[LogInfo(msg=f'Playing {bag} at {arg("rate")}x'), play]),
        RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
            LogInfo(msg='Bag finished: saving the map.'), TimerAction(period=2.0, actions=[save_map])])),
        RegisterEventHandler(OnProcessExit(target_action=save_map, on_exit=[
            TimerAction(period=1.0, actions=[EmitEvent(event=Shutdown(reason='replay finished'))])])),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Bag folder, e.g. ~/bags/official/static'),
        DeclareLaunchArgument('out', description='Run folder for trajectories + map, e.g. ~/results/static_A_s0'),
        DeclareLaunchArgument('config', default_value='A', description='Configuration (A implemented)'),
        DeclareLaunchArgument('rate', default_value='0.5', description='Playback speed (plan: 0.5)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Show RViz2'),
        OpaqueFunction(function=setup),
    ])
