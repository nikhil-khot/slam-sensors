#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- one run = world x config x seed (Implementation Proposal 4).
#
#   bash Code/pipeline/run_condition.sh static A 0            # Condition 1, no added noise (seed 0)
#   RVIZ=true bash Code/pipeline/run_condition.sh static A 0  # same, watching the map + paths in RViz2
#
# 1. Checks the official bag's SHA-256 against ~/bags/official/SHA256SUMS (from fetch_bags.sh).
# 2. Writes run_info.yaml (commit, bag checksum, versions) into ~/results/<world>_<config>_s<seed>/.
# 3. Replays the bag through the config's SLAM (launch/replay.launch.py, sync mode, -r 0.5): trajectories + map.
# 4. Scores it (Code/evaluation/metrics.py): metrics.json with ATE (+ RPE).
# A run whose metrics.json already exists is skipped (so an interrupted batch resumes); RERUN=1 forces it.
# Seed 0 = the clean bag. Seeds 1-10 (noise injection, Stage 3.1) are not available yet.
# =============================================================================
set -euo pipefail
WORLD="${1:?usage: run_condition.sh <static|dynamic> <config> <seed>}"
CONFIG="${2:?config, e.g. A}"
SEED="${3:?seed, e.g. 0}"
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
BAGS="${BAGS_DIR:-$HOME/bags/official}"
RUN="${RESULTS_DIR:-$HOME/results}/${WORLD}_${CONFIG}_s${SEED}"
VENV_PY="$HOME/.venvs/slam-eval/bin/python"
die() { printf '\033[31mERROR: %s\033[0m\n' "$*"; exit 1; }

[ "$SEED" = 0 ] || die "seed $SEED needs noise injection (Stage 3.1), not available yet -- use seed 0"
[ -d "$BAGS/$WORLD" ] || die "no bag at $BAGS/$WORLD -- run: bash Code/pipeline/fetch_bags.sh"
if [ -f "$RUN/metrics.json" ] && [ "${RERUN:-0}" != 1 ]; then echo "$RUN already done (RERUN=1 to redo)"; exit 0; fi
[ "$(pgrep -fc 'ros2 bag play' || true)" = 0 ] || die "another replay is running -- one run at a time"

echo "== checking the bag"
( cd "$BAGS" && grep " $WORLD/" SHA256SUMS | sha256sum -c --quiet - ) || die "$WORLD bag checksum mismatch"
rm -rf "$RUN" && mkdir -p "$RUN"
cat > "$RUN/run_info.yaml" <<EOF
world: $WORLD
config: $CONFIG
seed: $SEED
date: '$(date -Iseconds)'
commit: $(git -C "$REPO" rev-parse --short HEAD)$( [ -z "$(git -C "$REPO" status --porcelain -- Code)" ] || echo ' (uncommitted changes in Code/)')
bag_sha256: $(grep " $WORLD/" "$BAGS/SHA256SUMS" | cut -d' ' -f1)
machine: $(whoami)@$(hostname)
versions: {ros_gz: '$(dpkg-query -W -f='${Version}' ros-humble-ros-gz 2>/dev/null | cut -d- -f1)', slam_toolbox: '$(dpkg-query -W -f='${Version}' ros-humble-slam-toolbox 2>/dev/null | cut -d- -f1)', evo: '$("$VENV_PY" -m pip show evo 2>/dev/null | awk '/^Version/{print $2}')'}
EOF

echo "== replaying $WORLD through config $CONFIG (~$(( 2 * 200 / 60 + 1 )) min at -r 0.5)"
set +u; source /opt/ros/humble/setup.bash; source "$HOME/eece5550_ws/install/setup.bash"; set -u
ros2 launch "$REPO/Code/pipeline/launch/replay.launch.py" bag:="$BAGS/$WORLD" out:="$RUN" config:="$CONFIG" \
  rate:="${RATE:-0.5}" rviz:="${RVIZ:-false}" > "$RUN/replay.log" 2>&1 || die "replay failed -- see $RUN/replay.log"
grep -oE "saved [0-9]+ estimated poses.*" "$RUN/replay.log" || true
[ -s "$RUN/traj_est.tum" ] || die "no estimated trajectory -- see $RUN/replay.log"
[ -f "$RUN/map.pgm" ] || echo "warning: no map saved -- see $RUN/replay.log"

echo "== scoring"
"$VENV_PY" "$REPO/Code/evaluation/metrics.py" "$RUN"
