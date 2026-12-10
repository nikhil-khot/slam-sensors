#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- one run = world x config x seed (Implementation Proposal 4).
#
#   bash Code/pipeline/run_condition.sh static A 0            # Condition 1, no added noise (seed 0), ~3.5 min
#   RVIZ=true bash Code/pipeline/run_condition.sh static A 0  # same, watching the map + paths in RViz2;
#                                                             # RViz2 stays open at the end until you close it
#   RATE=0.5 ...                                              # slower playback (slow machines), ~7 min
#
# 1. Checks the official bag's SHA-256 against ~/bags/official/SHA256SUMS (from fetch_bags.sh).
# 2. Writes run_info.yaml (commit, bag checksum, versions) into results/<config>/<world>/s<seed>/ in the repo
#    (e.g. results/A/static/s0/; RESULTS_DIR=<folder> to put them elsewhere). Save your RViz2 screenshot there as
#    rviz.png: it is kept when the run is redone (RERUN=1). replay.log stays out of git (local paths).
# 3. Replays the bag through the config's SLAM (launch/replay.launch.py, sync mode, -r 1): trajectories + map.
#    The bag starts only once SLAM and the recorder are listening. A replay that missed any ground-truth message
#    (started late, or stopped with Ctrl+C) or saved no map is not scored.
# 4. Scores it (Code/evaluation/metrics.py): metrics.json with ATE, RPE, map accuracy, ghost cells and the failure
#    flag (map_metrics.py), then rebuilds results/results.csv
#    (one row per run, Code/evaluation/collect_results.py).
# A run whose metrics.json already exists is skipped (so an interrupted batch resumes); RERUN=1 forces it.
# Seed 0 = the clean bag. Seeds 1-10 (noise injection, Stage 3.1) are not available yet.
# =============================================================================
set -euo pipefail
WORLD="${1:?usage: run_condition.sh <static|dynamic> <config> <seed>}"
CONFIG="${2:?config, e.g. A}"
SEED="${3:?seed, e.g. 0}"
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
BAGS="${BAGS_DIR:-$HOME/bags/official}"
RUN="${RESULTS_DIR:-$REPO/results}/${CONFIG}/${WORLD}/s${SEED}"
RATE="${RATE:-1}"
RVIZ="${RVIZ:-false}"
VENV_PY="$HOME/.venvs/slam-eval/bin/python"
die() { printf '\033[31mERROR: %s\033[0m\n' "$*"; exit 1; }

[ "$SEED" = 0 ] || die "seed $SEED needs noise injection (Stage 3.1), not available yet -- use seed 0"
[ -d "$BAGS/$WORLD" ] || die "no bag at $BAGS/$WORLD -- run: bash Code/pipeline/fetch_bags.sh"
if [ -f "$RUN/metrics.json" ] && [ "${RERUN:-0}" != 1 ]; then echo "$RUN already done (RERUN=1 to redo)"; exit 0; fi
[ "$(pgrep -fc 'ros2 bag play' || true)" = 0 ] || die "another replay is running -- one run at a time"

echo "== checking the bag"
( cd "$BAGS" && grep " $WORLD/" SHA256SUMS | sha256sum -c --quiet - ) || die "$WORLD bag checksum mismatch"
# Start from an empty run folder, but keep the RViz2 screenshot(s) the user saved there (rviz*.png).
KEEP=$(mktemp -d)
[ -d "$RUN" ] && find "$RUN" -maxdepth 1 -name 'rviz*.png' -exec mv {} "$KEEP"/ \;
rm -rf "$RUN" && mkdir -p "$RUN"
find "$KEEP" -maxdepth 1 -name 'rviz*.png' -exec mv {} "$RUN"/ \;
rmdir "$KEEP"
cat > "$RUN/run_info.yaml" <<EOF
world: $WORLD
config: $CONFIG
seed: $SEED
date: '$(date -Iseconds)'
commit: $(git -C "$REPO" rev-parse --short HEAD)$( [ -z "$(git -C "$REPO" status --porcelain -- Code)" ] || echo ' (uncommitted changes in Code/)')
bag_sha256: $(grep " $WORLD/" "$BAGS/SHA256SUMS" | cut -d' ' -f1)
machine: $(uname -m) $(hostname | sha256sum | cut -c1-8)   # CPU type + anonymous machine ID (no user/host names in git)
versions: {ros_gz: '$(dpkg-query -W -f='${Version}' ros-humble-ros-gz 2>/dev/null | cut -d- -f1)', slam_toolbox: '$(dpkg-query -W -f='${Version}' ros-humble-slam-toolbox 2>/dev/null | cut -d- -f1)', evo: '$("$VENV_PY" -m pip show evo 2>/dev/null | awk '/^Version/{print $2}')'}
EOF

BAG_S=$(awk '/duration:/{d=1} d && /nanoseconds:/{printf "%.1f", $2 / 1e9; exit}' "$BAGS/$WORLD/metadata.yaml")
echo "== replaying $WORLD through config $CONFIG at ${RATE}x (~$(awk -v b="$BAG_S" -v r="$RATE" 'BEGIN{printf "%.1f", b / r / 60 + 0.2}') min)"
if [ "$RVIZ" = true ]; then
  echo "   RViz2 stays open when the bag ends: take your screenshot, then close RViz2 (without saving) to finish."
  echo "   No RViz2 window within ~30 s? Ctrl+C, run 'wsl --shutdown' in PowerShell, open Ubuntu again, rerun."
  # Tell the user when the bag is done (the launch output goes to replay.log). Stops with this script.
  ( while kill -0 $$ 2>/dev/null; do
      if grep -q 'Map NOT saved' "$RUN/replay.log" 2>/dev/null; then
        echo "== bag finished, but the map was NOT saved -- close RViz2; this run can't be scored, run it again"; break
      elif grep -q 'close it to finish the run' "$RUN/replay.log" 2>/dev/null; then
        echo "== bag finished, map saved -- close RViz2 to score the run"; break
      fi
      sleep 2
    done ) &
fi
set +u; source /opt/ros/humble/setup.bash; source "$HOME/eece5550_ws/install/setup.bash"; set -u
ros2 launch "$REPO/Code/pipeline/launch/replay.launch.py" bag:="$BAGS/$WORLD" out:="$RUN" config:="$CONFIG" \
  rate:="$RATE" rviz:="$RVIZ" > "$RUN/replay.log" 2>&1 || die "replay failed -- see $RUN/replay.log"
grep -oE "saved [0-9]+ estimated poses.*" "$RUN/replay.log" || true
[ -s "$RUN/traj_est.tum" ] || die "no estimated trajectory -- see $RUN/replay.log"
# Only a replay of the whole bag counts: the recorder must have caught every ground-truth message in the bag
# (a run that started late or was stopped early misses some).
GT_BAG=$(awk '/name: \/ground_truth$/{f=1} f && /message_count:/{print $2; exit}' "$BAGS/$WORLD/metadata.yaml")
GT_RUN=$(grep -c . "$RUN/traj_gt.tum")
[ "$GT_RUN" = "$GT_BAG" ] || die "the replay recorded $GT_RUN of the bag's $GT_BAG ground-truth poses \
(started late or stopped early) -- not scored, run it again"
[ -f "$RUN/map.pgm" ] || die "no map saved -- not scored; see $RUN/replay.log"

echo "== scoring"
"$VENV_PY" "$REPO/Code/evaluation/metrics.py" "$RUN"
python3 "$REPO/Code/evaluation/collect_results.py" "$(dirname "$(dirname "$(dirname "$RUN")")")"
