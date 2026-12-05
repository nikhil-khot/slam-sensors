#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- Stage 3.1 repeatability test: same seed -> identical bag, different seed -> different bag.
#
#   bash Code/noise_injection/repeat_test.sh                  # static, seed 1, whole bag (~3 x 1.5 min, 3 x 1.5 GB)
#   bash Code/noise_injection/repeat_test.sh dynamic 4
#   DURATION=20 bash Code/noise_injection/repeat_test.sh      # first 20 s only (quick)
#
# Makes seed S twice and seed S+1 once in a temporary folder (deleted afterwards) and compares SHA-256.
# Each copy gets the standard folder name <world>_s<seed> (the bag stores its own file name, so only same-named
# bags can match): the SHA-256 printed for seed S is the one inject_noise.py gives in ~/bags/noisy/<world>_s<S>.
# =============================================================================
set -euo pipefail
WORLD="${1:-static}"
SEED="${2:-1}"
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="$HOME/.venvs/slam-eval/bin/python"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
EXTRA=()
[ -n "${DURATION:-}" ] && EXTRA=(--duration "$DURATION")

make() {  # make <seed> <copy>: prints the SHA-256 of the bag
  mkdir -p "$TMP/$2"
  local name="${WORLD}_s${SEED}"   # seed S's name for all three copies: only the seed differs
  "$PY" "$HERE/inject_noise.py" "$WORLD" "$1" "${EXTRA[@]}" --out "$TMP/$2/$name" >&2
  sha256sum "$TMP/$2/$name/$name.mcap" | cut -d' ' -f1
  rm -rf "$TMP/$2"
}

a=$(make "$SEED" a)
b=$(make "$SEED" b)
c=$(make "$((SEED + 1))" c)
echo "seed $SEED, run 1: $a"
echo "seed $SEED, run 2: $b"
echo "seed $((SEED + 1))       : $c"
FAIL=0
[ "$a" = "$b" ] && echo "PASS  same seed -> identical bag" || { echo "FAIL  same seed gave different bags"; FAIL=1; }
[ "$a" != "$c" ] && echo "PASS  different seed -> different bag" || { echo "FAIL  different seeds gave the same bag"; FAIL=1; }
exit $FAIL
