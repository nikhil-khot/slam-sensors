"""Replay one official bag through one configuration's SLAM (pipeline steps 2-4, Implementation Proposal 4).

  ros2 launch Code/pipeline/launch/replay.launch.py bag:=$HOME/bags/official/static out:=$HOME/EECE5550/results/seed0/A/static/s0 config:=A

Usually started by Code/pipeline/run_condition.sh. Runs, on the bag's clock:
  robot_state_publisher (our Waffle, for the static sensor transforms)
  + the configuration's odometry and SLAM:
      A: raw wheel odometry /odom as odom -> base_footprint TF + slam_toolbox (sync, config/slam_toolbox_sync.yaml)
      B: rf2o lidar odometry (from /scan alone) as odom -> base_footprint TF + slam_toolbox (same as A)
      C: RTAB-Map rgbd_odometry (camera only) + RTAB-Map (config/rtabmap.yaml)
      D: Code/slam_ekf (wheel odometry /odom + IMU /imu) as odom -> base_footprint TF + slam_toolbox (same as A)
      E: rgbd_odometry + robot_localization EKF (visual odometry + IMU, config/ekf_standin.yaml) + RTAB-Map
      F: Config D + the camera (Level 3, Stage 6.1): Code/slam_ekf also fuses rgbd_odometry's motion; same slam_toolbox
  + Code/evaluation/pose_recorder.py (traj_est/gt/odom.tum in `out`; traj_odom = the odometry SLAM is given)
  + ros2 bag play --clock -r <rate>, started only once SLAM and the recorder subscribe (wait_for_subscribers.py)
When the bag ends: the map is saved to out/map.pgm + map.yaml and everything stops.
rviz:=true shows the map, the scan and the estimated (red) vs. true (green) path. RViz2 then stays open after the
map is saved (time for a screenshot) and the run ends when you close it. Closing it earlier doesn't stop the replay.
rate:=1 plays the bag in real time (~3.5 min); slam_toolbox's sync mode gives the same result at 0.5x, 1x and 2x.
C and E play /scan only so pose_recorder has timestamps; no camera-config node subscribes to it (and /odom is not played).
"""
import os
import tempfile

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
CONFIG_DIR = os.path.join(PIPELINE, 'config')

# RTAB-Map packages: ros-humble-rtabmap-ros >= 0.21.4 has rtabmap_odom + rtabmap_slam; older versions have only
# rtabmap_ros (then set both to 'rtabmap_ros').
RTABMAP_ODOM_PKG = 'rtabmap_odom'
RTABMAP_SLAM_PKG = 'rtabmap_slam'

CAMERA = ['/camera/image_raw', '/camera/camera_info', '/camera/depth/image_raw']
# Topics each configuration needs from the bag (no /clock: `--clock` publishes the bag's own time instead).
TOPICS = {
    'A': ['/scan', '/odom', '/ground_truth'],
    'B': ['/scan', '/ground_truth'],
    'C': CAMERA + ['/scan', '/ground_truth'],
    'D': ['/scan', '/odom', '/imu', '/ground_truth'],
    'E': CAMERA + ['/imu', '/scan', '/ground_truth'],
    'F': CAMERA + ['/scan', '/odom', '/imu', '/ground_truth'],
}
# Who must be listening before the bag starts (else the start of the bag is missed and the result changes).
_VO = {topic: ['rgbd_odometry', 'rtabmap'] for topic in CAMERA}
LISTENERS = {
    'A': {'/scan': ['slam_toolbox', 'pose_recorder'], '/odom': ['odom_to_tf', 'pose_recorder'],
          '/ground_truth': ['pose_recorder']},
    'B': {'/scan': ['slam_toolbox', 'rf2o', 'pose_recorder'], '/odom_rf2o': ['pose_recorder'],
          '/ground_truth': ['pose_recorder']},
    'C': {**_VO, '/rtabmap/odom': ['rtabmap', 'pose_recorder'], '/scan': ['pose_recorder'],
          '/ground_truth': ['pose_recorder']},
    # Config D: the EKF reads /odom + /imu; the recorder logs the EKF output (/odometry/ekf) as the odometry
    'D': {'/scan': ['slam_toolbox', 'pose_recorder'], '/odom': ['slam_ekf'], '/imu': ['slam_ekf'],
          '/odometry/ekf': ['pose_recorder'], '/ground_truth': ['pose_recorder']},
    'E': {**_VO, '/imu': ['ekf_filter_node'], '/rtabmap/odom': ['ekf_filter_node'],
          '/odometry/ekf': ['rtabmap', 'pose_recorder'], '/scan': ['pose_recorder'],
          '/ground_truth': ['pose_recorder']},
    'F': {**{topic: ['rgbd_odometry'] for topic in CAMERA}, '/rtabmap/odom': ['slam_ekf'],
          '/scan': ['slam_toolbox', 'pose_recorder'], '/odom': ['slam_ekf'], '/imu': ['slam_ekf'],
          '/odometry/ekf': ['pose_recorder'], '/ground_truth': ['pose_recorder']},
}
# The odometry SLAM is given, recorded as traj_odom.tum.
ODOM_TOPIC = {'A': '/odom', 'B': '/odom_rf2o', 'C': '/rtabmap/odom', 'D': '/odometry/ekf', 'E': '/odometry/ekf',
              'F': '/odometry/ekf'}
# After creating its publishers, the player waits this long before playing, so they connect to every listener.
# 1 s was too short now and then (3 times, with and without RViz2): the listeners got nothing for the bag's first
# ~2 s and the run was not scored. A new ROS program that misses the others' first announcements only finds them
# at the next one, ~3 s later -- 5 s covers that.
PLAY_DELAY_S = '5.0'


def slam_nodes(config, sim_time):
    """The odometry + SLAM nodes of one configuration."""
    rtabmap_yaml = os.path.join(CONFIG_DIR, 'rtabmap.yaml')
    images = [('rgb/image', '/camera/image_raw'), ('rgb/camera_info', '/camera/camera_info'),
              ('depth/image', '/camera/depth/image_raw')]
    # How RTAB-Map receives the camera (2026-12-06). By default it subscribes "best effort": DDS then drops any image
    # that doesn't arrive in one go, and with ~2 MB per RGB + depth pair ~80 % of the frames never reached the
    # odometry (~3 of 15 per second) -> it lost track in the turns. qos 1 = reliable: every frame arrives.
    # Queues of 10 messages per topic / 30 to match them up, instead of 1, so a busy moment doesn't drop a frame.
    camera_input = {'qos': 1, 'qos_camera_info': 1, 'topic_queue_size': 10, 'sync_queue_size': 30}
    visual_odometry = Node(
        package=RTABMAP_ODOM_PKG, executable='rgbd_odometry', name='rgbd_odometry', namespace='rtabmap',
        output='log', remappings=images,
        # Our camera stamps RGB, depth and camera_info identically -> exact sync (approx_sync paired an RGB image
        # with a neighbouring depth image whenever one of the two had been dropped).
        parameters=[rtabmap_yaml, sim_time, camera_input, {
            'frame_id': 'base_footprint', 'odom_frame_id': 'odom', 'approx_sync': False,
            'wait_for_transform': 0.2,
            'publish_tf': config == 'C'}])      # Configs E, F: the EKF publishes odom -> base_footprint instead
    if config in ('A', 'B', 'D', 'F'):
        if config in ('D', 'F'):
            # Config D: our EKF (Code/slam_ekf, wheel odometry + IMU gyro) publishes odom -> base_footprint.
            # Config F: the same filter with the camera's visual odometry as a third input.
            odometry = Node(package='slam_ekf', executable='ekf_node', name='slam_ekf',
                            output='both' if config == 'F' else 'log',     # F: how many camera updates were used
                            parameters=[os.path.join(CODE, 'slam_ekf', 'config', 'ekf.yaml'),
                                        {'publish_tf': True, 'vo_topic': '/rtabmap/odom' if config == 'F' else ''}])
        elif config == 'B':
            # Config B: rf2o estimates the motion from consecutive scans alone (no wheels, no IMU), stamped with the
            # scan's time. It starts at the identity pose (no init topic) and checks for a new scan `freq` times a
            # second; 50 Hz >> the lidar's 5 Hz, so no scan is skipped. Log level error: it warns on every idle check.
            odometry = Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node', name='rf2o',
                            output='log', arguments=['--ros-args', '--log-level', 'error'],
                            parameters=[sim_time, {
                                'laser_scan_topic': '/scan', 'odom_topic': '/odom_rf2o', 'publish_tf': True,
                                'base_frame_id': 'base_footprint', 'odom_frame_id': 'odom',
                                'init_pose_from_topic': '', 'freq': 50.0}])
        else:
            # Config A: the raw wheel odometry is the odometry SLAM gets.
            odometry = Node(package='tb3_slam_sim', executable='odom_to_tf.py', output='log',
                            parameters=[sim_time, {'odom_topic': '/odom'}])
        return ([visual_odometry] if config == 'F' else []) + [
            odometry,
            Node(package='slam_toolbox', executable='sync_slam_toolbox_node', name='slam_toolbox', output='log',
                 parameters=[os.path.join(CONFIG_DIR, 'slam_toolbox_sync.yaml')]),
        ]
    nodes = [
        visual_odometry,
        Node(package=RTABMAP_SLAM_PKG, executable='rtabmap', name='rtabmap', namespace='rtabmap', output='log',
             arguments=['--delete_db_on_start'],
             remappings=images + [('odom', '/rtabmap/odom' if config == 'C' else '/odometry/ekf'),
                                  ('map', '/map')],
             # approx_sync stays on here: in Config E the odometry (the EKF's, 30 Hz) has its own timestamps.
             # RTAB-Map publishes /map only while something subscribes to it: pose_recorder does, for the whole run.
             parameters=[rtabmap_yaml, sim_time, camera_input, {
                 'frame_id': 'base_footprint', 'subscribe_depth': True, 'subscribe_rgb': True, 'approx_sync': True,
                 'wait_for_transform': 0.2,
                 'database_path': os.path.join(tempfile.gettempdir(), f'rtabmap_{config}.db')}]),
    ]
    if config == 'E':
        nodes.append(Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='log',
                          parameters=[os.path.join(CONFIG_DIR, 'ekf_standin.yaml'), sim_time],
                          remappings=[('odometry/filtered', '/odometry/ekf')]))
    return nodes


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
        ExecuteProcess(cmd=['python3', os.path.join(CODE, 'evaluation', 'pose_recorder.py'), '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', f'out_dir:={out}',
                            '-p', f'odom_topic:={ODOM_TOPIC[config]}'], output='screen'),
    ] + slam_nodes(config, sim_time)
    wait = ExecuteProcess(cmd=['python3', os.path.join(PIPELINE, 'wait_for_subscribers.py')]
                          + [f'{topic}={",".join(nodes)}' for topic, nodes in LISTENERS[config].items()], output='screen')
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '-r', arg('rate'), '--delay', PLAY_DELAY_S,
                               '--topics'] + TOPICS[config], output='screen')

    def listeners_ready(event, context):
        if event.returncode == 0:
            return [LogInfo(msg=f'Playing {bag} at {arg("rate")}x'), play]
        return [LogInfo(msg='SLAM / recorder never subscribed: stopping (nothing played).'),
                EmitEvent(event=Shutdown(reason='listeners not ready'))]
    # map_saver_cli is a new ROS program too: it may need ~3 s to find slam_toolbox's /map (see PLAY_DELAY_S). Its
    # default wait of 2 s was too short once (2026-12-06, Condition 4 with RViz2: no map saved) -> wait up to 10 s.
    save_map = ExecuteProcess(cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', os.path.join(out, 'map'),
                                   '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0'],
                              output='screen')

    # The run ends once the map is saved -- or, with RViz2 open, when RViz2 is closed after that.
    state = {'rviz_open': arg('rviz').lower() in ('true', '1', 'yes'), 'map_saved': False}
    finish = [TimerAction(period=1.0, actions=[EmitEvent(event=Shutdown(reason='replay finished'))])]

    def map_saved(event, context):
        state['map_saved'] = True     # = the map saver is done (successfully or not); run_condition.sh checks the file
        saved = 'Map saved' if event.returncode == 0 else 'Map NOT saved (map_saver failed, the run will not be scored)'
        if state['rviz_open']:
            return [LogInfo(msg=f'{saved}. RViz2 stays open: close it to finish the run.')]
        return [LogInfo(msg=f'{saved}.')] + finish

    def rviz_closed(event, context):
        state['rviz_open'] = False
        return finish if state['map_saved'] else [LogInfo(msg='RViz2 closed: the replay continues without it.')]

    if state['rviz_open']:
        rviz = Node(package='rviz2', executable='rviz2', output='log',
                    arguments=['-d', os.path.join(CONFIG_DIR, 'replay.rviz')], parameters=[sim_time])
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
        DeclareLaunchArgument('out', description='Run folder for trajectories + map, e.g. <repo>/results/seed0/A/static/s0'),
        DeclareLaunchArgument('config', default_value='A', description='Configuration (A, B, C, D, E or F)'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Playback speed (1 = real time; 0.5 for slow machines)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Show RViz2 (stays open until you close it)'),
        OpaqueFunction(function=setup),
    ])
