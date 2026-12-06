# Third-party code

Code we didn't write, copied into the repo because there is no ROS 2 Humble apt package for it. This way every machine
builds exactly the same version with `colcon build`, like our own packages, and nobody has to install it separately.

| Folder | What it is | Used by | Upstream | Version | Licence |
|---|---|---|---|---|---|
| `rf2o_laser_odometry/` | rf2o: odometry from consecutive 2D lidar scans alone (range flow) | Config B (task 3.3): `Code/pipeline/launch/replay.launch.py` | [MAPIRlab/rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry), branch `ros2` | commit `b38c68e` (2023-04-28) | GPL-3.0 (`LICENSE` in the folder) |

## Our change to rf2o (the only one)

`src/CLaserOdometry2DNode.cpp`, in `setLaserPoseFromTf()` (marked `EECE 5550 change`):

```cpp
laser_tf.rotate(Eigen::AngleAxisd(0.5 * (last_scan.angle_min + last_scan.angle_max), Eigen::Vector3d::UnitZ()));
```

- **Why:** rf2o assumes beam *u* is at angle −fov/2 + *u* · step, i.e. a scan centred on the lidar's forward (x) axis.
  Our lidar follows the TurtleBot3 convention and scans from 0 to 6.28 rad. rf2o then reads every beam 180° off, so
  each step the robot takes forward comes out as a step backward: on Condition 3 the robot "drove" the route mirrored
  (SLAM ATE 7.75 m, rf2o's odometry 10.6 m off), while the turns were right.
- **What it does:** turns rf2o's idea of the lidar's mounting by the scan's centre angle (here 3.14 rad), so its beam
  angles match the real ones. For a scan that is already centred (angle_min = −angle_max) the angle is 0: no change.
- **Result:** Condition 3 (static, seed 0) SLAM ATE **14.4 cm**, rf2o's odometry alone 47.8 cm.

How we run it (`replay.launch.py`): node name `rf2o`, `/scan` in, `/odom_rf2o` + TF `odom -> base_footprint` out,
starting at the identity pose (`init_pose_from_topic: ''`), `freq: 50` (rf2o checks for a new scan 50 times a second,
far more than the lidar's 5 Hz, so no scan is skipped), log level `error` (it warns on every check without a new scan).

## Updating

Don't before the end of Stage 4 (the code is frozen for the 100 runs). After that: replace the folder with the new
upstream commit, re-apply the change above, re-run Conditions 3 + 4, update the version in the table.
