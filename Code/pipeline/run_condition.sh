#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- one run = world x config x seed (Implementation Proposal 4).
#
#   bash Code/pipeline/run_condition.sh static A 0            # Condition 1, no added noise (seed 0), ~3.5 min
#   RVIZ=true bash Code/pipeline/run_condition.sh static A 0  # same, watching the map + paths in RViz2;
#                                                             # RViz2 stays open at the end until you close it
#   RATE=0.5 ...                                              # slower playback (slow machines), ~7 min
#   bash Code/pipeline/run_condition.sh dynamic D 3           # Condition 8, noisy seed 3 (Stage 4)
#
# 1. Seed 0 = the clean official bag: checks its SHA-256 against ~/bags/official/SHA256SUMS (from fetch_bags.sh).
#    Seeds 1-10 = the noisy copy ~/bags/noisy/<world>_s<seed>/ (Code/noise_injection/inject_noise.py; made here
#    first if it's missing, ~1.5 min, 1.5 GB): checks that its noise.yaml matches (world, seed, noise scale 1,
#    made from this official bag) and that the bag's SHA-256 is the one noise.yaml recorded.
# 2. Writes run_info.yaml (commit, bag checksum, versions) into the run folder in the repo: seed 0 ->
#    results/seed0/<config>/<world>/s0/, seeds 1-10 -> results/seeds1-10/<config>/<world>/s<seed>/
#    (RESULTS_DIR=<folder> puts <config>/<world>/s<seed>/ there instead). Save your RViz2 screenshot there as
#    rviz.png: it is kept when the run is redone (RERUN=1). replay.log stays out of git (local paths).
# 3. Replays the bag through the config's SLAM (launch/replay.launch.py, sync mode, -r 1): trajectories + map.
#    The bag starts only once SLAM and the recorder are listening. A replay that missed any ground-truth message
#    (started late, or stopped with Ctrl+C) or saved no map is not scored.
# 4. Scores it (Code/evaluation/metrics.py): metrics.json with ATE, RPE, map accuracy, ghost cells and the failure
#    flag (map_metrics.py), then rebuilds that set's results.csv (results/seed0/ or results/seeds1-10/;
#    one row per run, Code/evaluation/collect_results.py).
# A run whose metrics.json already exists is skipped (so an interrupted batch resumes); RERUN=1 forces it.
#
# Level 3 (Stage 6; whole batches: Code/pipeline/run_level3.sh). Results go to results/level3/ instead:
#   bash Code/pipeline/run_condition.sh static F 1                # Config F (Conditions 11 / 12) -> config_f/ (seed 0: results/seed0/)
#   NOISE_SCALE=2 bash Code/pipeline/run_condition.sh static D 1  # every noise magnitude x2 -> noise_sweep/x2/
#   bash Code/pipeline/run_condition.sh random A 1                # worlds random / corridor (bags in ~/bags/level3) -> worlds/
#   NO_CAMERA=1 ...     # A, B, D only: a noisy bag without the camera topics (20 MB, ~15 s to make); same noise on the rest
#   PARALLEL=1 ROS_DOMAIN_ID=31 ...   # allow other replays next to this one; each needs its own ROS_DOMAIN_ID (A, B, D only)
#   COLLECT=0 ...       # don't rebuild results.csv after this run (the batch does it once at the end)
# All 100 runs of seeds 1-10, one seed at a time: Code/pipeline/run_seeds.sh.
# =============================================================================
set -euo pipefail
WORLD="${1:?usage: run_condition.sh <static|dynamic|random|corridor> <config> <seed>}"
CONFIG="${2:?config, e.g. A}"
SEED="${3:?seed, e.g. 0}"
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
SCALE="${NOISE_SCALE:-1}"
case "$WORLD" in
  static|dynamic)  BAGS="${BAGS_DIR:-$HOME/bags/official}" ;;
  random|corridor) BAGS="${BAGS_DIR:-$HOME/bags/level3}" ;;
  *) echo "unknown world: $WORLD"; exit 1 ;;
esac
NOISY="${NOISY_DIR:-$HOME/bags/noisy}"
if [[ "$WORLD" = random || "$WORLD" = corridor ]]; then SET=level3/worlds
elif [ "$SEED" = 0 ]; then SET=seed0                           # clean development runs
elif [ "$SCALE" != 1 ]; then SET="level3/noise_sweep/x$SCALE"
elif [ "$CONFIG" = F ]; then SET=level3/config_f
else SET=seeds1-10; fi                                         # the official runs
RUN="${RESULTS_DIR:-$REPO/results/$SET}/${CONFIG}/${WORLD}/s${SEED}"
RATE="${RATE:-1}"
RVIZ="${RVIZ:-false}"
VENV_PY="$HOME/.venvs/slam-eval/bin/python"
die() { printf '\033[31mERROR: %s\033[0m\n' "$*"; exit 1; }

[[ "$SEED" =~ ^[0-9]+$ ]] || die "seed must be a number (0 = clean bag, 1-10 = noisy)"
[ -d "$BAGS/$WORLD" ] || die "no bag at $BAGS/$WORLD -- run: bash Code/pipeline/fetch_bags.sh"
if [ -f "$RUN/metrics.json" ] && [ "${RERUN:-0}" != 1 ]; then echo "$RUN already done (RERUN=1 to redo)"; exit 0; fi
[[ "$SEED" != 0 || "$SCALE" = 1 ]] || die "seed 0 is the clean bag: no noise to scale"
CAMERA=True
if [ "${NO_CAMERA:-0}" = 1 ]; then
  [[ "$CONFIG" =~ ^[ABD]$ ]] || die "config $CONFIG needs the camera topics (NO_CAMERA=1 is for A, B, D)"
  CAMERA=False
fi
if [ "${PARALLEL:-0}" = 1 ]; then
  [[ "$CONFIG" =~ ^[ABD]$ ]] || die "config $CONFIG depends on the machine's load: run it alone, not with PARALLEL=1"
  [ -n "${ROS_DOMAIN_ID:-}" ] || die "PARALLEL=1 needs a ROS_DOMAIN_ID of its own"
else
  [ "$(pgrep -fc 'ros2 bag play' || true)" = 0 ] || die "another replay is running -- one run at a time"
fi

echo "== checking the bag"
( cd "$BAGS" && grep " $WORLD/" SHA256SUMS | sha256sum -c --quiet - ) || die "$WORLD bag checksum mismatch"
OFFICIAL_SHA=$(grep " $WORLD/" "$BAGS/SHA256SUMS" | cut -d' ' -f1)
if [ "$SEED" = 0 ]; then
  BAG="$BAGS/$WORLD"
  BAG_INFO="bag_sha256: $OFFICIAL_SHA"
else
  BAG="$NOISY/${WORLD}_s${SEED}"
  NOISE_ARGS=()
  if [ "$SCALE" != 1 ]; then BAG="${BAG}_x${SCALE}"; NOISE_ARGS+=(--scale "$SCALE"); fi
  if [ "$CAMERA" = False ]; then BAG="${BAG}_nocam"; NOISE_ARGS+=(--no-camera); fi
  if [ ! -d "$BAG" ]; then
    echo "== making the noisy bag $BAG (seed $SEED, noise x$SCALE, ~1.5 min; ~15 s without camera)"
    "$VENV_PY" "$REPO/Code/noise_injection/inject_noise.py" "$WORLD" "$SEED" --bags "$BAGS" --out "$BAG" \
      ${NOISE_ARGS[@]+"${NOISE_ARGS[@]}"} || die "noise injection failed"
  fi
  # The noisy bag must be the one its noise.yaml describes: this world, seed and noise scale, made from this
  # official bag, and unchanged since (its SHA-256).
  read -r N_WORLD N_SEED N_SCALE N_CAM N_SRC N_SHA N_COMMIT < <("$VENV_PY" - "$BAG/noise.yaml" <<'PY'
import sys, yaml
n = yaml.safe_load(open(sys.argv[1]))
print(n['world'], n['seed'], float(n['scale']), n['camera'], n['source_sha256'], n['sha256'], n.get('commit', '?'))
PY
) || die "can't read $BAG/noise.yaml"
  [ "$N_WORLD $N_SEED $N_SCALE $N_CAM" = "$WORLD $SEED $(awk -v s="$SCALE" 'BEGIN{printf (s==int(s)) ? "%.1f" : "%g", s}') $CAMERA" ] \
    || die "$BAG/noise.yaml is for world $N_WORLD, seed $N_SEED, scale $N_SCALE, camera $N_CAM -- not this run"
  [ "$N_SRC" = "$OFFICIAL_SHA" ] || die "$BAG was made from a different official $WORLD bag"
  MCAP=$(ls "$BAG"/*.mcap)
  [ "$(sha256sum "$MCAP" | cut -d' ' -f1)" = "$N_SHA" ] || die "$MCAP changed since it was made (SHA-256)"
  BAG_INFO="bag_sha256: $N_SHA   # noisy copy, seed $SEED
official_bag_sha256: $OFFICIAL_SHA
noise_commit: $N_COMMIT"
  [ "$SCALE" = 1 ] || BAG_INFO="$BAG_INFO
noise_scale: $SCALE   # every noise magnitude x $SCALE"
  [ "$CAMERA" = True ] || BAG_INFO="$BAG_INFO
bag_without_camera: true   # same noise on every other topic"
fi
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
$BAG_INFO
machine: $(uname -m) $(hostname | sha256sum | cut -c1-8)   # CPU type + anonymous machine ID (no user/host names in git)
versions: {ros_gz: '$(dpkg-query -W -f='${Version}' ros-humble-ros-gz 2>/dev/null | cut -d- -f1)', slam_toolbox: '$(dpkg-query -W -f='${Version}' ros-humble-slam-toolbox 2>/dev/null | cut -d- -f1)', evo: '$("$VENV_PY" -m pip show evo 2>/dev/null | awk '/^Version/{print $2}')'}
EOF

BAG_S=$(awk '/duration:/{d=1} d && /nanoseconds:/{printf "%.1f", $2 / 1e9; exit}' "$BAG/metadata.yaml")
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
ros2 launch "$REPO/Code/pipeline/launch/replay.launch.py" bag:="$BAG" out:="$RUN" config:="$CONFIG" \
  rate:="$RATE" rviz:="$RVIZ" > "$RUN/replay.log" 2>&1 || die "replay failed -- see $RUN/replay.log"
grep -oE "saved [0-9]+ estimated poses.*" "$RUN/replay.log" || true
[ -s "$RUN/traj_est.tum" ] || die "no estimated trajectory -- see $RUN/replay.log"
# Only a replay of the whole bag counts: the recorder must have caught every ground-truth message in the bag
# (a run that started late or was stopped early misses some).
GT_BAG=$(python3 - "$BAG/metadata.yaml" <<'PY'
import sys, yaml
info = yaml.safe_load(open(sys.argv[1]))['rosbag2_bagfile_information']
print(next(t['message_count'] for t in info['topics_with_message_count'] if t['topic_metadata']['name'] == '/ground_truth'))
PY
)
GT_RUN=$(grep -c . "$RUN/traj_gt.tum")
[ "$GT_RUN" = "$GT_BAG" ] || die "the replay recorded $GT_RUN of the bag's $GT_BAG ground-truth poses \
(started late or stopped early) -- not scored, run it again"
[ -f "$RUN/map.pgm" ] || die "no map saved -- not scored; see $RUN/replay.log"

echo "== scoring"
"$VENV_PY" "$REPO/Code/evaluation/metrics.py" "$RUN"
[ "${COLLECT:-1}" = 0 ] || python3 "$REPO/Code/evaluation/collect_results.py" "$(dirname "$(dirname "$(dirname "$RUN")")")"
