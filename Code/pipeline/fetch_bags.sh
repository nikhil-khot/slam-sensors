#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- download the official bags from the team repo's GitHub release and check them.
#
#   bash Code/pipeline/fetch_bags.sh            # release bags-v1 -> ~/bags/official/{static,dynamic}
#   bash Code/pipeline/fetch_bags.sh bags-v2    # another release
#
# Needs the GitHub CLI logged in once:  sudo apt install gh  &&  gh auth login
# (Or download the .tar files from the release page in a browser into ~/bags/official and run this script:
# it skips the download when the files are already there.)
# Every run must start from bags whose checksums pass (Implementation Proposal 2.1).
# =============================================================================
set -euo pipefail
TAG="${1:-bags-v1}"
OUT="${BAGS_DIR:-$HOME/bags/official}"
REPO_SLUG="mic0430/EECE5550_Proj"
mkdir -p "$OUT" && cd "$OUT"

if ! { [ -f static.tar ] && [ -f dynamic.tar ] && [ -f SHA256SUMS ]; }; then
  command -v gh >/dev/null || { echo "Install the GitHub CLI first: sudo apt install gh && gh auth login"; exit 1; }
  echo "Downloading release $TAG from $REPO_SLUG ..."
  rm -f static.tar dynamic.tar SHA256SUMS env_manifest.txt   # leftovers of an interrupted download
  # No --clobber: Ubuntu 22.04's own gh (2.4.0, `sudo apt install gh`) doesn't have it.
  gh release download "$TAG" -R "$REPO_SLUG"
fi
for w in static dynamic; do
  [ -d "$w" ] || { echo "Unpacking $w.tar"; tar -xf "$w.tar"; }
done
echo "Checking SHA-256 checksums:"
sha256sum -c SHA256SUMS
echo "Official bags ready in $OUT (e.g. ros2 bag info $OUT/static)"
