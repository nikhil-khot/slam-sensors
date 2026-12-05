"""Replay one official bag through one configuration's SLAM (pipeline steps 2-4, Implementation Proposal 4).

  ros2 launch Code/pipeline/launch/replay.launch.py bag:=$HOME/bags/official/static out:=$HOME/results/A/static/s0

Usually started by Code/pipeline/run_condition.sh. Runs, on the bag's clock:
  robot_state_publisher (our Waffle, for the static sensor transforms)
  + the configuration's odometry as odom -> base_footprint TF   (Config A: raw wheel odometry /odom;
                                                                   Config D: Code/slam_ekf, /odom + /imu)
  + slam_toolbox in sync mode (Code/pipeline/config/slam_toolbox_sync.yaml, the same for A/B/D/F)
  + Code/evaluation/pose_recorder.py (traj_est/gt/odom.tum in `out`)
  + ros2 bag play --clock -r <rate>, started only once SLAM and the recorder subscribe (wait_for_subscribers.py)
When the bag ends: the map is saved to out/map.pgm + map.yaml and everything stops.
rviz:=true shows the map, the scan and the estimated (red) vs. true (green) path. RViz2 then stays open after the
map is saved (time for a screenshot) and the run ends when you close it. Closing it earlier doesn't stop the replay.
rate:=1 plays the bag in real time (~3.5 min); slam_toolbox's sync mode gives the same result at 0.5x, 1x and 2x.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.abspath(__file__))
PIPELINE = os.path.dirname(HERE)
CODE = os.path.dirname(PIPELINE)
# Topics each configuration needs from the bag (no /clock: `--clock` publishes the bag's own time instead).
TOPICS = {'A': ['/scan', '/odom', '/ground_truth'],
          'D': ['/scan', '/odom', '/imu', '/ground_truth']}
# Who must be listening before the bag starts (else the start of the bag is missed and the result changes).
LISTENERS = {'A': {'/scan': ['slam_toolbox', 'pose_recorder'], '/odom': ['odom_to_tf', 'pose_recorder'],
                   '/ground_truth': ['pose_recorder']},
             # Config D: the EKF reads /odom + /imu; the recorder logs the EKF output (/odometry/ekf) as the odometry
             'D': {'/scan': ['slam_toolbox', 'pose_recorder'], '/odom': ['slam_ekf'], '/imu': ['slam_ekf'],
                   '/odometry/ekf': ['pose_recorder'], '/ground_truth': ['pose_recorder']}}
PLAY_DELAY_S = '1.0'   # after creating its publishers, the player waits this long so they connect to every listener


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    config, out, bag = arg('config').upper(), os.path.expanduser(arg('out')), os.path.expanduser(arg('bag'))
    if config not in TOPICS:
        raise RuntimeError(f'config {config} is not implemented yet (available: {", ".join(TOPICS)})')
    os.makedirs(out, exist_ok=True)
    sim_time = {'use_sim_time': True}
    xacro = os.path.join(get_package_share_directory('tb3_slam_description'), 'urdf', 'waffle_slam.urdf.xacro')

    if config == 'D':
        # Config D: our EKF (Code/slam_ekf, wheel odometry + IMU gyro) publishes odom -> base_footprint, and the
        # recorder's traj_odom.tum gets the EKF output -- the odometry SLAM is given here.
        odometry = Node(package='slam_ekf', executable='ekf_node', name='slam_ekf', output='log',
                        parameters=[os.path.join(CODE, 'slam_ekf', 'config', 'ekf.yaml'), {'publish_tf': True}])
        recorder_odom = ['-r', '/odom:=/odometry/ekf']
    else:
        # Config A: the raw wheel odometry is the odometry SLAM gets.
        odometry = Node(package='tb3_slam_sim', executable='odom_to_tf.py', output='log',
                        parameters=[sim_time, {'odom_topic': '/odom'}])
        recorder_odom = []
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[sim_time, {'robot_description': ParameterValue(Command(['xacro ', xacro]), value_type=str)}]),
        odometry,
        Node(package='slam_toolbox', executable='sync_slam_toolbox_node', name='slam_toolbox', output='log',
             parameters=[os.path.join(PIPELINE, 'config', 'slam_toolbox_sync.yaml')]),
        ExecuteProcess(cmd=['python3', os.path.join(CODE, 'evaluation', 'pose_recorder.py'), '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', f'out_dir:={out}'] + recorder_odom, output='screen'),
    ]
    wait = ExecuteProcess(cmd=['python3', os.path.join(PIPELINE, 'wait_for_subscribers.py')]
                          + [f'{topic}={",".join(nodes)}' for topic, nodes in LISTENERS[config].items()], output='screen')
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '-r', arg('rate'), '--delay', PLAY_DELAY_S,
                               '--topics'] + TOPICS[config], output='screen')

    def listeners_ready(event, context):
        if event.returncode == 0:
            return [LogInfo(msg=f'Playing {bag} at {arg("rate")}x'), play]
        return [LogInfo(msg='SLAM / recorder never subscribed: stopping (nothing played).'),
                EmitEvent(event=Shutdown(reason='listeners not ready'))]
    save_map = ExecuteProcess(cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', os.path.join(out, 'map'),
                                   '--ros-args', '-p', 'use_sim_time:=true'], output='screen')

    # The run ends once the map is saved -- or, with RViz2 open, when RViz2 is closed after that.
    state = {'rviz_open': arg('rviz').lower() in ('true', '1', 'yes'), 'map_saved': False}
    finish = [TimerAction(period=1.0, actions=[EmitEvent(event=Shutdown(reason='replay finished'))])]

    def map_saved(event, context):
        state['map_saved'] = True
        if state['rviz_open']:
            return [LogInfo(msg='Map saved. RViz2 stays open: close it to finish the run.')]
        return finish

    def rviz_closed(event, context):
        state['rviz_open'] = False
        return finish if state['map_saved'] else [LogInfo(msg='RViz2 closed: the replay continues without it.')]

    if state['rviz_open']:
        rviz = Node(package='rviz2', executable='rviz2', output='log',
                    arguments=['-d', os.path.join(PIPELINE, 'config', 'replay.rviz')], parameters=[sim_time])
        actions += [rviz, RegisterEventHandler(OnProcessExit(target_action=rviz, on_exit=rviz_closed))]
    actions += [
        wait,
        RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=listeners_ready)),
        RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
            LogInfo(msg='Bag finished: saving the map.'), TimerAction(period=2.0, actions=[save_map])])),
        RegisterEventHandler(OnProcessExit(target_action=save_map, on_exit=map_saved)),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Bag folder, e.g. ~/bags/official/static'),
        DeclareLaunchArgument('out', description='Run folder for trajectories + map, e.g. ~/results/A/static/s0'),
        DeclareLaunchArgument('config', default_value='A', description='Configuration (A, D implemented)'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Playback speed (1 = real time; 0.5 for slow machines)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Show RViz2 (stays open until you close it)'),
        OpaqueFunction(function=setup),
    ])
