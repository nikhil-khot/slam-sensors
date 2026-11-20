#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- end-to-end environment smoke test (~1-2 min)
#   Gazebo Fortress (custom Waffle in test_room)
#     -> /scan /imu /odom /ground_truth /camera  -> drive -> slam_toolbox -> /map -> RViz2
#
# Opens the Gazebo and RViz2 windows for about a minute, then closes them.
# Needs the workspace built (the setup script's --user step does it).
# Usage:   bash smoke_test.sh          (GPU rendering)
#          SW=1 bash smoke_test.sh     (force CPU rendering, for comparison)
# =============================================================================
set +u
source /opt/ros/humble/setup.bash
WS="${EECE5550_WS:-$HOME/eece5550_ws}"
[ -f "$WS/install/setup.bash" ] || { echo "Workspace not built: cd $WS && colcon build --symlink-install"; exit 1; }
source "$WS/install/setup.bash"
unset LIBGL_ALWAYS_SOFTWARE
if ls /usr/lib/wsl/lib/libcuda.so* >/dev/null 2>&1; then export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA; fi
[ "$SW" = 1 ] && export LIBGL_ALWAYS_SOFTWARE=1
export ROS_DOMAIN_ID=77          # isolated from anything else you have running
LOG=/tmp/eece5550_smoke; rm -rf "$LOG"; mkdir -p "$LOG"
FAIL=0
pass() { printf '  \033[32mPASS\033[0m  %s\n' "$*"; }
fail() { printf '  \033[31mFAIL\033[0m  %s\n' "$*"; FAIL=1; }
info() { printf '  info  %s\n' "$*"; }

cleanup() {
  kill -INT $SLAM_PID $SIM_PID 2>/dev/null; sleep 4
  pkill -f 'ign gazebo'; pkill -f parameter_bridge; pkill -f robot_state_publisher
  pkill -f odom_to_tf; pkill -f rviz2; pkill -f async_slam_toolbox_node
} 2>/dev/null
trap cleanup EXIT

info "OpenGL renderer:$(glxinfo -B 2>/dev/null | grep -m1 'renderer string' | cut -d: -f2-)"
echo "Starting Gazebo + RViz2 (first launch can take ~30-60 s)..."
ros2 launch tb3_slam_sim sim.launch.py > "$LOG/sim.log" 2>&1 &
SIM_PID=$!
t0=$(date +%s)
for _ in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q '^/ground_truth$' && break; sleep 2; done
info "simulation up after $(( $(date +%s) - t0 )) s"
sleep 5

ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true > "$LOG/slam.log" 2>&1 &
SLAM_PID=$!

echo "Sensor rates (wall-clock Hz):"
for t in /scan /imu /odom /ground_truth /joint_states /camera/image_raw /camera/depth/image_raw; do
  r=$(timeout 8 ros2 topic hz "$t" 2>&1 | grep -m1 'average rate' | awk '{print $3}')
  [ -n "$r" ] && pass "$(printf '%-26s %s Hz' "$t" "$r")" || fail "$t no data"
done

echo "Lidar sees the room:"
seen=$(timeout 6 ros2 topic echo /scan --once --full-length 2>/dev/null | awk '/^ranges:/{f=1;next} /^intensities:/{f=0} f && /^- /{n++; if ($2 != ".inf" && $2+0 > 0.5) g++} END{printf "%d %d", g, n}')
read -r g n <<< "${seen:-0 0}"
[ "${n:-0}" -gt 0 ] && [ "$g" -gt $((n / 2)) ] && pass "$g of $n beams hit something beyond 0.5 m" \
  || fail "lidar returns only short/no ranges ($g of $n beams beyond 0.5 m) -- see cpu_render in sim.launch.py"

echo "Driving 0.2 m/s for 3 s:"
pos() { timeout 5 ros2 topic echo "$1" --once 2>/dev/null | awk '/position:/{getline; print $2; exit}'; }
x0=$(pos /ground_truth)
timeout 4 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" >/dev/null 2>&1
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
sleep 1
x1=$(pos /ground_truth)
moved=$(awk -v a="$x0" -v b="$x1" 'BEGIN{ if (a=="" || b=="") print ""; else printf "%.2f", b-a }')
awk -v m="$moved" 'BEGIN{ exit !(m != "" && m > 0.3) }' && pass "robot moved ${moved} m (ground truth)" || fail "robot did not move (ground truth: '$x0' -> '$x1')"

rtf=$(timeout 6 ign topic -e -n 1 -t /stats 2>/dev/null | grep -m1 real_time_factor | awk '{print $2}')
info "Gazebo real-time factor ${rtf:-unknown} (1.00 = real time)"

m=$(timeout 25 ros2 topic echo /map --once --no-arr 2>/dev/null | grep -E '^\s+(width|height):' | awk '{print $2}' | paste -sd x)
w=${m%x*}; h=${m#*x}
if [ -n "$m" ] && [ "${w:-0}" -ge 60 ] && [ "${h:-0}" -ge 60 ]; then pass "slam_toolbox mapped the room (${m} cells)"
else fail "map missing or too small (${m:-none} cells; a 6x5 m room is ~120x100)"; fi

for p in 'ign gazebo' rviz2 async_slam_toolbox_node parameter_bridge; do
  pgrep -f "$p" >/dev/null && pass "$p running" || fail "$p not running (see $LOG)"
done
info "memory: $(free -h | awk '/^Mem:/{print $3" used / "$2}')"

if [ "$FAIL" -eq 0 ]; then printf '\n\033[1;32mSMOKE TEST PASSED\033[0m\n'
else printf '\n\033[1;31mSMOKE TEST FAILED\033[0m -- logs in %s\n' "$LOG"; fi
exit $FAIL
