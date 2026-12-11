#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- the official runs of Stage 4.2: Conditions 1-10 (Configs A-E x static + dynamic) x seeds 1-10.
#
#   bash Code/pipeline/run_seeds.sh            # seeds 1-10 = 100 runs, ~7 h (headless)
#   bash Code/pipeline/run_seeds.sh 3 5        # seeds 3-5 only
#   KEEP_BAGS=1 bash Code/pipeline/run_seeds.sh 1 1   # keep the noisy bags afterwards
#
# Results: results/seeds1-10/<config>/<world>/s<seed>/ + results/seeds1-10/results.csv (one row per run).
# One seed at a time, to stay within the disk space (Troubleshoot / Progress 4.2): make that seed's two noisy bags
# (static + dynamic, ~1.5 GB each), run all 10 conditions on them with run_condition.sh, then delete the two bags.
# A seed always gives the identical bag (noise.yaml + SHA-256), so a deleted bag can be made again for any re-run.
#
# Resumes where it stopped: run_condition.sh skips every run that already has a metrics.json. A run that fails is
# listed at the end and the batch carries on; that seed's bags are kept, so re-running the batch only redoes it.
# A log of the whole batch goes to ~/run_seeds_<date>.log (each run's own log: replay.log in its results folder).
# =============================================================================
set -uo pipefail
FIRST="${1:-1}"
LAST="${2:-10}"
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
NOISY="${NOISY_DIR:-$HOME/bags/noisy}"
CONFIGS="${CONFIGS:-A B C D E}"
MIN_FREE_GB=5                     # needed on the disk that holds WSL's virtual disk (C: on Windows) per seed
LOG="$HOME/run_seeds_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$LOG") 2>&1

free_gb() {   # free space where the bags land; on WSL also on C:, where WSL's virtual disk file grows
  local a b
  a=$(df -BG --output=avail "$(dirname "$NOISY")" | tail -1 | tr -dc 0-9)
  b=$( [ -d /mnt/c ] && df -BG --output=avail /mnt/c | tail -1 | tr -dc 0-9 || echo "$a")
  echo $(( a < b ? a : b ))
}

echo "== $(date)  seeds $FIRST-$LAST, configs $CONFIGS, commit $(git -C "$REPO" rev-parse --short HEAD)"
[ -z "$(git -C "$REPO" status --porcelain -- Code)" ] \
  || echo "   WARNING: uncommitted changes in Code/ -- official runs should come from the frozen tag (Stage 4.1)"
FAILED=()
START=$(date +%s)
for SEED in $(seq "$FIRST" "$LAST"); do
  FREE=$(free_gb)
  if [ "$FREE" -lt "$MIN_FREE_GB" ]; then
    echo "== STOP: only ${FREE} GB free (need ${MIN_FREE_GB}) before seed $SEED"; break
  fi
  echo "== seed $SEED  ($(date +%H:%M), ${FREE} GB free)"
  SEED_OK=1
  for WORLD in static dynamic; do
    for CONFIG in $CONFIGS; do
      echo "-- seed $SEED  $WORLD  $CONFIG  ($(date +%H:%M))"
      if ! bash "$REPO/Code/pipeline/run_condition.sh" "$WORLD" "$CONFIG" "$SEED"; then
        FAILED+=("$WORLD $CONFIG $SEED"); SEED_OK=0
      fi
    done
  done
  if [ "$SEED_OK" = 1 ] && [ "${KEEP_BAGS:-0}" != 1 ]; then
    rm -rf "$NOISY/static_s$SEED" "$NOISY/dynamic_s$SEED"
    echo "== seed $SEED done, noisy bags deleted"
  else
    echo "== seed $SEED done, noisy bags kept ($NOISY)"
  fi
done

echo "== $(date)  finished in $(( ($(date +%s) - START) / 60 )) min"
if [ ${#FAILED[@]} -gt 0 ]; then
  echo "== ${#FAILED[@]} run(s) FAILED -- run the batch again to redo them (finished runs are skipped):"
  printf '   %s\n' "${FAILED[@]}"
  exit 1
fi
echo "== all runs scored: ${RESULTS_DIR:-$REPO/results/seeds1-10}/results.csv"
