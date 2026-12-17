#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- the Level 3 runs (Stage 6), headless, seeds 1-10. All results: results/level3/.
#
#   bash Code/pipeline/run_level3.sh fusion          # 6.1  Config F, Conditions 11 + 12      20 runs, ~2 h
#   bash Code/pipeline/run_level3.sh worlds          # 6.2  random + corridor x A, D          40 runs, ~25 min
#   bash Code/pipeline/run_level3.sh sweep           # 6.4  noise x0.5, x2, x4 x A, D x static + dynamic   120 runs, ~1 h
#   bash Code/pipeline/run_level3.sh sweep 1 3       # seeds 1-3 only
#   KEEP_BAGS=1 ...                                  # keep the noisy bags afterwards
#
# sweep: noise x1 = the official runs (results/seeds1-10), noise x0 = the clean runs (results/seed0); not run again.
# sweep + worlds use only A and D, whose result depends on the data alone, not on the computer's speed: JOBS (4) replays run
# side by side at double speed from bags without the camera. Checked 2026-12-16: gives the official seed-1 results
# byte for byte. fusion runs one at a time in real time, like C and E (RTAB-Map's camera odometry is live).
#
# Resumes where it stopped (finished runs are skipped); failed runs are listed at the end: run the same command again.
# Log: ~/run_level3_<what>_<date>.log
# =============================================================================
set -uo pipefail
WHAT="${1:?usage: run_level3.sh <fusion|worlds|sweep> [first seed] [last seed]}"
FIRST="${2:-1}"
LAST="${3:-10}"
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
NOISY="${NOISY_DIR:-$HOME/bags/noisy}"
JOBS="${JOBS:-4}"
MIN_FREE_GB=5
RUN="$REPO/Code/pipeline/run_condition.sh"
OUT="${RESULTS_DIR:-$REPO/results/level3}"
LOG="$HOME/run_level3_${WHAT}_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$LOG") 2>&1
free_gb() { local d; d=$([ -d /mnt/c ] && echo /mnt/c || dirname "$NOISY"); df -BG --output=avail "$d" | tail -1 | tr -dc 0-9; }

echo "== $(date)  $WHAT, seeds $FIRST-$LAST, commit $(git -C "$REPO" rev-parse --short HEAD)"
[ -z "$(git -C "$REPO" status --porcelain -- Code)" ] \
  || echo "   WARNING: uncommitted changes in Code/ -- commit them before the final runs"
[ "$(pgrep -fc 'ros2 bag play' || true)" = 0 ] || { echo "ERROR: another replay is running"; exit 1; }
START=$(date +%s)
FAILED="$(mktemp)"

# ---- one run. $1 = results folder, $2 = world, $3 = config, $4 = seed, $5 = noise scale
run() {
  RESULTS_DIR="$1" NOISE_SCALE="$5" COLLECT=0 bash "$RUN" "$2" "$3" "$4" || echo "$2 $3 seed $4 noise x$5" >> "$FAILED"
}

# ---- JOB_LIST side by side: worker k of JOBS takes every JOBS-th run, each worker in its own ROS domain
pool() {
  local k i workers=()
  for k in $(seq 0 $((JOBS - 1))); do
    (
      export PARALLEL=1 NO_CAMERA=1 RATE="${RATE:-2}" ROS_DOMAIN_ID=$((31 + k))
      for ((i = k; i < ${#JOB_LIST[@]}; i += JOBS)); do
        read -r dir world config seed scale <<< "${JOB_LIST[i]}"
        out=$(run "$dir" "$world" "$config" "$seed" "$scale" 2>&1)
        echo "-- $(date +%H:%M) $world $config seed $seed noise x$scale: $(grep -E 'ATE|ERROR|already done' <<< "$out" | head -1)"
      done
    ) &
    workers+=($!)
  done
  wait "${workers[@]}"      # not a bare `wait`: that also waits for the log's tee, which only ends with this script
}
# ---- make a camera-free noisy bag if needed (one at a time, before the workers start)
bag() {   # world seed scale
  local name="$1_s$2" args=(--no-camera)
  [ -z "${BAGS_DIR:-}" ] || args+=(--bags "$BAGS_DIR")            # rehearsals with other clean bags
  if [ "$3" != 1 ]; then name="${name}_x$3"; args+=(--scale "$3"); fi
  [ -d "$NOISY/${name}_nocam" ] || "$HOME/.venvs/slam-eval/bin/python" "$REPO/Code/noise_injection/inject_noise.py" \
    "$1" "$2" "${args[@]}" --out "$NOISY/${name}_nocam" | head -1
  BAGS_MADE+=("$NOISY/${name}_nocam")
}

JOB_LIST=(); BAGS_MADE=(); SETS=()
case "$WHAT" in
  fusion)
    SETS=("$OUT/config_f")
    for SEED in $(seq "$FIRST" "$LAST"); do
      [ "$(free_gb)" -ge "$MIN_FREE_GB" ] || { echo "== STOP: less than ${MIN_FREE_GB} GB free before seed $SEED"; break; }
      for WORLD in static dynamic; do
        echo "-- seed $SEED  $WORLD  F  ($(date +%H:%M), $(free_gb) GB free)"
        run "$OUT/config_f" "$WORLD" F "$SEED" 1
        [ "${KEEP_BAGS:-0}" = 1 ] || rm -rf "$NOISY/${WORLD}_s$SEED"
      done
    done ;;
  sweep)
    for SCALE in ${SCALES:-0.5 2 4}; do
      SETS+=("$OUT/noise_sweep/x$SCALE")
      for SEED in $(seq "$FIRST" "$LAST"); do for WORLD in static dynamic; do
        bag "$WORLD" "$SEED" "$SCALE"
        for CONFIG in A D; do JOB_LIST+=("$OUT/noise_sweep/x$SCALE $WORLD $CONFIG $SEED $SCALE"); done
      done; done
    done
    echo "== ${#JOB_LIST[@]} runs, $JOBS at a time"; pool ;;
  worlds)
    SETS=("$OUT/worlds")
    for SEED in $(seq "$FIRST" "$LAST"); do for WORLD in random corridor; do
      bag "$WORLD" "$SEED" 1
      for CONFIG in A D; do JOB_LIST+=("$OUT/worlds $WORLD $CONFIG $SEED 1"); done
    done; done
    echo "== ${#JOB_LIST[@]} runs, $JOBS at a time"; pool ;;
  *) echo "unknown: $WHAT (fusion | worlds | sweep)"; exit 1 ;;
esac

for s in "${SETS[@]}"; do [ ! -d "$s" ] || python3 "$REPO/Code/evaluation/collect_results.py" "$s"; done
echo "== $(date)  finished in $(( ($(date +%s) - START) / 60 )) min"
if [ -s "$FAILED" ]; then
  echo "== $(wc -l < "$FAILED") run(s) FAILED -- run the same command again to redo them:"; sed 's/^/   /' "$FAILED"
  exit 1
fi
[ "${KEEP_BAGS:-0}" = 1 ] || [ ${#BAGS_MADE[@]} = 0 ] || rm -rf "${BAGS_MADE[@]}"
echo "== all runs scored: $OUT"
