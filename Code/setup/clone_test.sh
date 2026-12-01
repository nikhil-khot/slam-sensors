#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- fresh-clone test: does a branch work on a teammate's machine? (~3-4 min)
#
# Clones one branch (its committed state) into a brand-new workspace inside Ubuntu,
# exactly the way a teammate gets the repo, then:
#   1. checks every script under Code/ that starts with "#!" is executable in git
#   2. builds the workspace with colcon --symlink-install
#   3. runs smoke_test.sh against that new workspace (opens Gazebo + RViz2 for ~1-2 min)
#
# Why: a repo on a Windows drive (/mnt/c) hides problems -- every file there looks
# executable, and files that were never committed still exist. A fresh clone inside
# Ubuntu has neither, like every teammate's machine. mic0430 runs this before merging.
#
# Usage:   bash clone_test.sh                     # the branch you are on (committed state only)
#          bash clone_test.sh origin/feat/ekf     # a pull request branch (run `git fetch` first)
#          SW=1 bash clone_test.sh <branch>       # CPU rendering for everything (passed to smoke_test.sh)
# Needs the full install (setup_ros2_humble_wsl.sh). Your own workspace is not touched.
# =============================================================================
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)" || exit 1
REF="${1:-HEAD}"
SHA="$(git -C "$REPO" rev-parse --verify --quiet "${REF}^{commit}")" \
  || { echo "Unknown branch/commit '$REF' (for a pull request branch: git fetch, then origin/<branch>)"; exit 1; }
T=/tmp/eece5550_clone_test
WS="$T/ws"
CLONE="$WS/src/EECE5550"
FAIL=0
pass() { printf '  \033[32mPASS\033[0m  %s\n' "$*"; }
fail() { printf '  \033[31mFAIL\033[0m  %s\n' "$*"; FAIL=1; }
result() {
  if [ "$FAIL" -eq 0 ]; then printf '\n\033[1;32mCLONE TEST PASSED\033[0m  %s (%s)\n' "$REF" "${SHA:0:7}"
  else printf '\n\033[1;31mCLONE TEST FAILED\033[0m  %s (%s) -- files in %s\n' "$REF" "${SHA:0:7}" "$T"; fi
  exit "$FAIL"
}

echo "Fresh clone of $REF (${SHA:0:7}) into $CLONE"
rm -rf "$T"; mkdir -p "$WS/src"
# A local clone copies every object, so any commit of this repo can be checked out.
git clone -q --no-checkout "$REPO" "$CLONE" && git -C "$CLONE" -c advice.detachedHead=false checkout -q "$SHA" \
  || { fail "clone"; result; }

echo "Scripts are executable in git:"
n=0
while IFS= read -r -d '' f; do
  [ "$(head -c2 "$CLONE/$f")" = "#!" ] || continue
  n=$((n + 1))
  [ -x "$CLONE/$f" ] && pass "$f" || fail "$f is not executable -- fix: git update-index --chmod=+x \"$f\""
done < <(git -C "$CLONE" ls-files -z -- Code)
[ "$n" -gt 0 ] || pass "(no scripts)"
[ "$FAIL" -eq 0 ] || result

# Only this new workspace on top of ROS -- nothing from your own ~/eece5550_ws.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
echo "Build (colcon --symlink-install):"
if (source /opt/ros/humble/setup.bash && cd "$WS" && colcon build --symlink-install > "$T/build.log" 2>&1); then
  pass "$(grep -m1 -E '^Summary:' "$T/build.log")"
else
  fail "build failed -- see $T/build.log"; tail -20 "$T/build.log"; result
fi

echo "Smoke test on the fresh workspace:"
EECE5550_WS="$WS" bash "$CLONE/Code/setup/smoke_test.sh" || FAIL=1
result
