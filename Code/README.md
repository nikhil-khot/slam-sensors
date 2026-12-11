# Code

All project code lives here. The repo is cloned into `~/eece5550_ws/src/`, so `colcon build` (run in
`~/eece5550_ws`) finds every ROS package under `Code/` automatically.

| Folder | What | Status |
|---|---|---|
| [`setup/`](setup/) | Environment setup kit: installer, smoke test, fresh-clone test, version manifests | ✅ |
| [`third_party/`](third_party/) | Code we didn't write, copied in so every machine builds the same version: `rf2o_laser_odometry` (lidar odometry for Config B, GPL-3.0, upstream `b38c68e` + one fix — see its README) | ✅ |
| [`tb3_slam_description/`](tb3_slam_description/) | Custom TurtleBot3 Waffle for Gazebo Fortress (`urdf/waffle_slam.urdf.xacro`): 640×480 RGB-D camera @ 15 Hz, 360° lidar @ 5 Hz, IMU @ 200 Hz, wheel odometry `/odom`, ground truth `/ground_truth`; no built-in noise; Gazebo publishes no `odom → base_footprint` TF. Picture of where each sensor sits: [`Robot Sensors.png`](../Project%20Log/Robot%20Sensors.png) (`tools/sensor_layout.py`) | ✅ |
| [`tb3_slam_sim/`](tb3_slam_sim/) | `launch/sim.launch.py` (Gazebo + robot + ROS bridge + RViz2), `worlds/test_room.sdf`, `config/bridge.yaml`, `rviz/sim.rviz`, `scripts/odom_to_tf.py` | ✅ (test world) |
| static + dynamic worlds, route follower, official recording | Progress tasks 1.4–1.6 | planned |
| `benchmark/` | Repeat check before the 100 runs (same bag + seed, 3× → same numbers) | planned |
| EKF, noise injection, evaluation | Level 2 pipeline | planned |

## Adding a ROS package

```bash
cd ~/eece5550_ws/src/EECE5550/Code
ros2 pkg create --build-type ament_python <package_name>     # or ament_cmake for C++
cd ~/eece5550_ws && colcon build --symlink-install --packages-select <package_name>
source install/setup.bash
```

**Scripts must be executable in git.** `ros2 run` and `ros2 launch` only start files with the executable flag.
Every script (first line `#!/usr/bin/env python3` or `#!/usr/bin/env bash`) needs it:

```bash
chmod +x <file>                          # in Ubuntu: git records the flag when you commit
git update-index --chmod=+x <file>       # committing from Windows: git can't see the flag there, set it like this
```

Before merging a pull request, mic0430 runs `Code/setup/clone_test.sh` on the branch: a fresh clone inside
Ubuntu (like every teammate's machine), checked, built and smoke-tested.
