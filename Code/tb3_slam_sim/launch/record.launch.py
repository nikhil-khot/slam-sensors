"""One-command recording (Stages 1.3 dev clips, 1.4 official bags): headless simulation + route follower + rosbag2.

  ros2 launch tb3_slam_sim record.launch.py world:=lab_static out:=$HOME/bags/<name>            # whole route
  ros2 launch tb3_slam_sim record.launch.py world:=lab_static out:=$HOME/bags/<name> clip:=30    # 30 s dev clip

- Simulation without windows (gui/rviz off) and without the odom -> base_footprint TF (odom_tf:=false): each
  configuration supplies its own TF when the bag is replayed. Built-in sensor noise is off in the robot model.
- Records every sensor at once (configs A-F are applied at replay) to MCAP with zstd compression; message times
  are simulation time.
- The route follower starts `start_delay` simulation seconds after the first ground-truth message (so the
  recording is already running), drives the route on ground truth, and when it finishes (or after `clip`
  seconds of driving) the whole launch stops and the bag is closed.
`out` must not exist yet (rosbag2 refuses to overwrite).

Level 3 worlds (Stage 6.2; Code/pipeline/record_level3.sh starts both):
- world:=lab_random also starts the random obstacles (scripts/random_movers.py + their bridge) and records their true
  positions (/mover/<name>).
- world:=corridor needs its own route and start: route:=corridor_route.yaml x:=1.2 y:=1.0.
- camera:=false leaves the camera topics out of the bag.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Everything any configuration needs at replay (Implementation Proposal, Stage 1.4). No point clouds, no /tf.
TOPICS = ['/scan', '/imu', '/odom', '/joint_states',
          '/camera/image_raw', '/camera/camera_info', '/camera/depth/image_raw', '/camera/depth/camera_info',
          '/ground_truth', '/tf_static', '/robot_description', '/clock', '/cmd_vel']
MOVERS = ['walker_s', 'walker_w', 'cart_n']          # lab_random only


def record_and_movers(context):
    """rosbag2 with the topics this world has, plus the random obstacles in lab_random."""
    get = lambda name: LaunchConfiguration(name).perform(context)
    topics = [t for t in TOPICS if get('camera') == 'true' or not t.startswith('/camera/')]
    actions = []
    if get('world') == 'lab_random':
        topics += [f'/mover/{name}' for name in MOVERS]
        bridge = os.path.join(get_package_share_directory('tb3_slam_sim'), 'config', 'movers_bridge.yaml')
        actions += [Node(package='ros_gz_bridge', executable='parameter_bridge', name='movers_bridge', output='screen',
                         parameters=[{'config_file': bridge, 'use_sim_time': True}]),
                    Node(package='tb3_slam_sim', executable='random_movers.py', output='screen',
                         parameters=[{'use_sim_time': True}])]
    record = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast', '--use-sim-time',
             '-o', get('out')] + topics,
        output='screen')
    return [record] + actions


def generate_launch_description():
    share = get_package_share_directory('tb3_slam_sim')
    arg = LaunchConfiguration

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={'world': arg('world'), 'gui': 'false', 'rviz': 'false', 'odom_tf': 'false',
                          'x': arg('x'), 'y': arg('y'), 'yaw': arg('yaw')}.items())

    follower = Node(
        package='tb3_slam_sim', executable='route_follower.py', output='screen',
        parameters=[{'use_sim_time': True,
                     'route_file': PathJoinSubstitution([share, 'config', arg('route')]),
                     'start_delay': ParameterValue(arg('start_delay'), value_type=float),
                     'max_time': ParameterValue(arg('clip'), value_type=float)}])

    stop_when_done = RegisterEventHandler(OnProcessExit(target_action=follower, on_exit=[
        LogInfo(msg='Route finished: stopping the recording.'),
        TimerAction(period=2.0, actions=[EmitEvent(event=Shutdown(reason='recording finished'))]),
    ]))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='lab_static',
                              description='lab_static, lab_dynamic, lab_random or corridor'),
        DeclareLaunchArgument('route', default_value='lab_route.yaml', description='Route file in tb3_slam_sim/config'),
        DeclareLaunchArgument('camera', default_value='true', description='Record the camera topics'),
        DeclareLaunchArgument('out', description='Bag folder to create, e.g. ~/bags/official_lab_static'),
        DeclareLaunchArgument('clip', default_value='0.0',
                              description='Seconds of driving to record (0 = the whole route)'),
        DeclareLaunchArgument('start_delay', default_value='5.0',
                              description='Simulation seconds to wait before driving (recording warms up)'),
        DeclareLaunchArgument('x', default_value='1.8', description='Start x (route start in the lab)'),
        DeclareLaunchArgument('y', default_value='2.0', description='Start y'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Start heading (rad)'),
        sim, OpaqueFunction(function=record_and_movers), follower, stop_when_done,
    ])
