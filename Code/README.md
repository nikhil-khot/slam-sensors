# Code

All project code lives here. The repo is cloned into `~/eece5550_ws/src/`, so `colcon build` (run in
`~/eece5550_ws`) finds every ROS package under `Code/` automatically.

| Folder | What | Status |
|---|---|---|
| [`setup/`](setup/) | Environment setup kit: installer, smoke test, version manifests | ✅ |
| [`tb3_slam_description/`](tb3_slam_description/) | Custom TurtleBot3 Waffle for Gazebo Fortress (`urdf/waffle_slam.urdf.xacro`): 640×480 RGB-D camera @ 15 Hz, 360° lidar @ 5 Hz, IMU @ 200 Hz, wheel odometry `/odom`, ground truth `/ground_truth`; no built-in noise; Gazebo publishes no `odom → base_footprint` TF | ✅ |
| [`tb3_slam_sim/`](tb3_slam_sim/) | `launch/sim.launch.py` (Gazebo + robot + ROS bridge + RViz2), `worlds/test_room.sdf`, `config/bridge.yaml`, `rviz/sim.rviz`, `scripts/odom_to_tf.py` | ✅ (test world) |
| static + dynamic worlds, route follower, official recording | Progress tasks 1.4–1.6 | planned |
| `benchmark/` | Cross-machine check (same bag + seed → same numbers) | planned |
| EKF, noise injection, evaluation | Level 2 pipeline | planned |

## Adding a ROS package

```bash
cd ~/eece5550_ws/src/EECE5550/Code
ros2 pkg create --build-type ament_python <package_name>     # or ament_cmake for C++
cd ~/eece5550_ws && colcon build --symlink-install --packages-select <package_name>
source install/setup.bash
```
