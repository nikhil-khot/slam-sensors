#!/usr/bin/env bash
# =============================================================================
# EECE 5550 "Sensors in SLAM" -- shared dev environment setup
# Target: Ubuntu 22.04 (WSL2, native, or a VM) + ROS 2 Humble + Gazebo Fortress + RViz2
#   Same full install on x86_64 (Windows/WSL2, PCs) and arm64 (Apple Silicon Mac VMs).
#
# Installs:
#   - ROS 2 Humble Desktop (only if missing; includes RViz2, rosbag2, rqt)
#   - Gazebo Fortress + ros_gz (the modern Gazebo officially paired with Humble; x86 and ARM builds)
#   - TurtleBot3 description / teleop / msgs (meshes for our custom Waffle in Code/tb3_slam_description)
#   - slam_toolbox (configs A, B, D), RTAB-Map (configs C, E)
#   - robot_localization (reference EKF to sanity-check our custom EKF)
#   - rosbag2 MCAP storage plugin
#   - Python venv ~/.venvs/slam-eval with evo (ATE/RPE), rosbags, pandas, scipy
#   - colcon workspace ~/eece5550_ws (builds the repo's ROS packages) and a managed block in ~/.bashrc
#
# Clone the repo into ~/eece5550_ws/src/EECE5550 FIRST (see Code/setup/README.md), then
# run from an Ubuntu terminal as your NORMAL user (not "sudo bash ..."):
#   bash setup_ros2_humble_wsl.sh            # everything (asks for sudo password once)
#   bash setup_ros2_humble_wsl.sh --system   # apt packages only
#   bash setup_ros2_humble_wsl.sh --user     # ~/.bashrc, workspace, Python venv only
#   bash setup_ros2_humble_wsl.sh --check    # verify the install
#   bash setup_ros2_humble_wsl.sh --manifest # write versions to ~/eece5550_env_<user>.txt
#
# Safe to re-run. If you get "$'\r': command not found", the file was saved with
# Windows line endings -- fix with:  sed -i 's/\r$//' setup_ros2_humble_wsl.sh
# =============================================================================
set -euo pipefail

WS="${EECE5550_WS:-$HOME/eece5550_ws}"
VENV="$HOME/.venvs/slam-eval"
MODE="${1:---all}"
MARK_BEGIN="# >>> eece5550-slam >>>"
MARK_END="# <<< eece5550-slam <<<"

log()  { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33mWARN: %s\033[0m\n' "$*"; }
die()  { printf '\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }

# shellcheck disable=SC1091
. /etc/os-release
[ "${VERSION_ID:-}" = "22.04" ] || die "ROS 2 Humble needs Ubuntu 22.04 (found ${PRETTY_NAME:-unknown})."

if [ "$(id -u)" -eq 0 ]; then SUDO=""; else SUDO="sudo"; fi

source_ros() { set +u; source /opt/ros/humble/setup.bash; set -u; }

APT_PKGS=(
  # ROS core + dev tools
  ros-humble-desktop
  ros-dev-tools
  # Simulation: Gazebo Fortress + ROS 2 bridge (x86 and ARM builds exist)
  ros-humble-ros-gz
  # TurtleBot3 Waffle (description = meshes for our custom model; teleop = keyboard driving)
  ros-humble-turtlebot3-description
  ros-humble-turtlebot3-teleop
  ros-humble-turtlebot3-msgs
  # SLAM + fusion
  ros-humble-slam-toolbox
  ros-humble-rtabmap-ros
  ros-humble-robot-localization
  # Recording / debugging
  ros-humble-rosbag2-storage-mcap
  ros-humble-tf2-tools
  ros-humble-xacro
  # Misc
  git curl python3-pip python3-venv mesa-utils
)

system_setup() {
  log "Base tools + universe repo"
  $SUDO apt-get update
  $SUDO apt-get install -y software-properties-common curl locales
  $SUDO add-apt-repository -y universe
  $SUDO locale-gen en_US en_US.UTF-8 >/dev/null

  if ! ls /etc/apt/sources.list.d/ 2>/dev/null | grep -qE '^ros2\.(list|sources)$'; then
    log "Adding ROS 2 apt source (official ros2-apt-source package)"
    ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
          | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    [ -n "$ver" ] || die "Could not look up the ros-apt-source release (network/GitHub rate limit?)."
    curl -fL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${UBUNTU_CODENAME}_all.deb"
    $SUDO dpkg -i /tmp/ros2-apt-source.deb
  else
    log "ROS 2 apt source already configured -- leaving it alone"
  fi

  log "Installing ROS 2 / Gazebo / TurtleBot3 / SLAM packages (this takes a while)"
  $SUDO apt-get update
  $SUDO apt-get upgrade -y
  $SUDO apt-get install -y "${APT_PKGS[@]}"

  if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    log "rosdep init"
    $SUDO rosdep init
  fi
}

write_bashrc_block() {
  local gpu_line="# (no NVIDIA GPU detected -- WSLg will use the default adapter)"
  if ls /usr/lib/wsl/lib/libcuda.so* >/dev/null 2>&1 || command -v nvidia-smi >/dev/null 2>&1; then
    gpu_line="export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA   # render on the dGPU, not the iGPU"
  fi

  cp ~/.bashrc ~/.bashrc.bak.eece5550
  sed -i "/^${MARK_BEGIN}\$/,/^${MARK_END}\$/d" ~/.bashrc
  cat >> ~/.bashrc <<EOF
${MARK_BEGIN}
# Managed by EECE5550 repo: Code/setup/setup_ros2_humble_wsl.sh -- re-running the script rewrites this block.
source /opt/ros/humble/setup.bash
[ -f "${WS}/install/setup.bash" ] && source "${WS}/install/setup.bash"
export TURTLEBOT3_MODEL=waffle
export RCUTILS_COLORIZED_OUTPUT=1
# Graphics: WSLg renders OpenGL through D3D12 (GPU accelerated).
${gpu_line}
# If Gazebo/RViz2 crash or show black windows, fall back to CPU rendering (slow):
# export LIBGL_ALWAYS_SOFTWARE=1
# evo_ape / evo_rpe / evo_traj from the analysis venv (appended so system python3 stays first)
export PATH="\$PATH:${VENV}/bin"
${MARK_END}
EOF

  if grep -nE '^[[:space:]]*export[[:space:]]+LIBGL_ALWAYS_SOFTWARE=1' ~/.bashrc | grep -v "${MARK_BEGIN}" >/dev/null; then
    warn "~/.bashrc has an active 'export LIBGL_ALWAYS_SOFTWARE=1' outside the managed block."
    warn "That forces CPU rendering (slow Gazebo, slow camera sensor). Comment it out unless GPU rendering breaks."
  fi
}

user_setup() {
  [ "$(id -u)" -ne 0 ] || die "The --user step must run as your normal user, not root."
  [ -f /opt/ros/humble/setup.bash ] || die "ROS 2 Humble not installed -- run with --system first."

  log "rosdep update"
  rosdep update || warn "rosdep update failed (network?) -- re-run later with: rosdep update"

  log "colcon workspace at ${WS}"
  mkdir -p "${WS}/src"
  ( source_ros; cd "${WS}" && colcon build --symlink-install )

  log "Python analysis venv at ${VENV} (evo, rosbags, pandas, scipy, matplotlib)"
  python3 -m venv "${VENV}"
  "${VENV}/bin/pip" install --quiet --upgrade pip
  # Pinned to the versions verified on the reference machine (Code/setup/manifests/reference_env.txt)
  "${VENV}/bin/pip" install --quiet evo==1.38.0 rosbags==0.11.9 numpy==2.2.6 pandas==2.3.3 \
                                    scipy==1.15.3 matplotlib==3.10.9

  log "~/.bashrc managed block"
  write_bashrc_block
}

check() {
  log "Verifying install"
  source_ros
  local p ok=1
  for p in rviz2 ros_gz_sim ros_gz_bridge turtlebot3_description slam_toolbox rtabmap_ros \
           robot_localization rosbag2_storage_mcap; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "  ok       $p"; else echo "  MISSING  $p"; ok=0; fi
  done
  if command -v ign >/dev/null && ign gazebo --versions >/dev/null 2>&1; then
    echo "  ok       Gazebo Fortress (ign gazebo $(ign gazebo --versions 2>/dev/null | head -1))"
  else echo "  MISSING  Gazebo Fortress (ign gazebo)"; ok=0; fi
  # our own packages (built from the repo by the --user step)
  [ -f "${WS}/install/setup.bash" ] && { set +u; source "${WS}/install/setup.bash"; set -u; }
  for p in tb3_slam_description tb3_slam_sim; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "  ok       $p (repo)"; else
      echo "  MISSING  $p -- clone the repo into ${WS}/src/EECE5550, then re-run with --user"; ok=0; fi
  done
  if [ -x "${VENV}/bin/evo_ape" ]; then echo "  ok       evo ($("${VENV}/bin/pip" show evo 2>/dev/null | awk '/^Version/{print $2}'))"; else echo "  MISSING  evo"; ok=0; fi
  if [ -f "${WS}/install/setup.bash" ]; then echo "  ok       workspace ${WS}"; else echo "  MISSING  workspace ${WS}"; ok=0; fi
  local adapter=""
  if ls /usr/lib/wsl/lib/libcuda.so* >/dev/null 2>&1; then adapter="MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA"; fi
  echo "  OpenGL:  $(env -u LIBGL_ALWAYS_SOFTWARE ${adapter} glxinfo -B 2>/dev/null | grep -m1 'renderer string' | cut -d: -f2-)"
  [ "$ok" -eq 1 ] && log "All good. Open a NEW terminal (or 'source ~/.bashrc') before using ROS." \
                  || die "Some components are missing -- see above."
}

# Writes the versions that matter to a text file so teammates can diff their setups.
manifest() {
  source_ros
  local out="${1:-$HOME/eece5550_env_$(whoami).txt}"
  local adapter=""
  if ls /usr/lib/wsl/lib/libcuda.so* >/dev/null 2>&1; then adapter="MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA"; fi
  {
    echo "# EECE 5550 environment manifest -- $(date -Iseconds) -- $(whoami)"
    echo "os        ${PRETTY_NAME}"
    echo "kernel    $(uname -r)"
    echo "renderer $(env -u LIBGL_ALWAYS_SOFTWARE ${adapter} glxinfo -B 2>/dev/null | grep -m1 'renderer string' | cut -d: -f2-)"
    echo "mem       $(free -h | awk '/^Mem:/{print $2}')   cpus $(nproc)"
    echo "# apt"
    dpkg-query -W -f='${Package} ${Version}\n' \
      ros-humble-desktop ros-humble-ros-gz ros-humble-ros-gz-sim ros-humble-ros-gz-bridge libignition-gazebo6 \
      ros-humble-turtlebot3-description ros-humble-slam-toolbox ros-humble-rtabmap-ros \
      ros-humble-robot-localization ros-humble-rosbag2-storage-mcap 2>/dev/null || true
    echo "# python venv"
    "${VENV}/bin/pip" freeze 2>/dev/null | grep -iE '^(evo|rosbags|numpy|scipy|pandas|matplotlib)=='
  } > "$out"
  log "Manifest written to $out"
  cat "$out"
}

case "$MODE" in
  --system)   system_setup ;;
  --user)     user_setup ;;
  --check)    check ;;
  --manifest) manifest "${2:-}" ;;
  --all)      system_setup; user_setup; check ;;
  *) die "Unknown option '$MODE' (use --all, --system, --user, --check, --manifest [FILE])" ;;
esac
