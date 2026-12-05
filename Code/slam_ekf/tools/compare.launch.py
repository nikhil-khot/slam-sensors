"""Play a bag through one odometry filter and record its output as TUM (Stage 3.2 comparison).

  ros2 launch Code/slam_ekf/tools/compare.launch.py bag:=$HOME/bags/noisy/static_s1_nocam out:=<folder> filter:=slam_ekf
  ros2 launch Code/slam_ekf/tools/compare.launch.py bag:=... out:=<folder> filter:=robot_localization

filter:=slam_ekf            our EKF node (config/ekf.yaml) -> out/traj_node.tum
filter:=robot_localization  robot_localization ekf_node (config/robot_localization.yaml), inputs with covariances
                            from tools/cov_relay.py -> out/traj_rl.tum
The bag (/odom, /imu, /tf_static) starts only once the filter and the recorder are listening
(Code/pipeline/wait_for_subscribers.py); everything stops when the bag ends. Score with tools/compare.py.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOOLS = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.dirname(TOOLS)
CODE = os.path.dirname(PKG)


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    bag, out, which = os.path.expanduser(arg('bag')), os.path.expanduser(arg('out')), arg('filter')
    os.makedirs(out, exist_ok=True)
    sim = {'use_sim_time': True}
    if which == 'slam_ekf':
        topic, tum = '/odometry/ekf', 'traj_node.tum'
        nodes = [Node(package='slam_ekf', executable='ekf_node', name='slam_ekf', output='log',
                      parameters=[os.path.join(PKG, 'config', 'ekf.yaml'), {'publish_tf': False}])]
        listeners = ['/odom=slam_ekf', '/imu=slam_ekf']
    elif which == 'robot_localization':
        topic, tum = '/odometry/filtered', 'traj_rl.tum'
        nodes = [Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='log',
                      parameters=[os.path.join(PKG, 'config', 'robot_localization.yaml')]),
                 ExecuteProcess(cmd=['python3', os.path.join(TOOLS, 'cov_relay.py'), '--ros-args',
                                     '-p', 'use_sim_time:=true'], output='log')]
        listeners = ['/odom=cov_relay', '/imu=cov_relay', '/odom_cov=ekf_filter_node', '/imu_cov=ekf_filter_node']
    else:
        raise RuntimeError(f'filter must be slam_ekf or robot_localization, not {which!r}')

    record = ExecuteProcess(cmd=['python3', os.path.join(TOOLS, 'record_odom.py'), '--ros-args',
                                 '-p', 'use_sim_time:=true', '-p', f'topic:={topic}',
                                 '-p', f'out:={os.path.join(out, tum)}'], output='screen')
    wait = ExecuteProcess(cmd=['python3', os.path.join(CODE, 'pipeline', 'wait_for_subscribers.py')] + listeners,
                          output='screen')
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '-r', arg('rate'), '--delay', '1.0',
                               '--topics', '/odom', '/imu', '/tf_static'], output='screen')

    def ready(event, context):
        return [play] if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='listeners not ready'))]

    return nodes + [record, wait,
                    RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=ready)),
                    RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
                        TimerAction(period=2.0, actions=[EmitEvent(event=Shutdown(reason='bag finished'))])]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag'),
        DeclareLaunchArgument('out'),
        DeclareLaunchArgument('filter', default_value='slam_ekf'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        OpaqueFunction(function=setup),
    ])
