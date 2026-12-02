#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- Stage 1.4: record the two official bags (once, on the reference machine) and package them.
#
#   bash Code/pipeline/record_official.sh          # ~10-15 min: lab_static, then lab_dynamic, whole route each
#
# 1. Refuses to start if Code/ has uncommitted changes (the bags are labelled with the commit that made them),
#    if another Gazebo is running, or if ~/bags/official/{static,dynamic} already exist (never overwrite).
# 2. Writes the environment manifest next to the bags.
# 3. Records each world with launch/record.launch.py (headless, route follower, all 13 topics, MCAP + zstd).
# 4. Checks each bag (13 topics, whole route), computes SHA-256 checksums, writes Code/pipeline/datasets.yaml
#    and ~/bags/official/SHA256SUMS, and packs one .tar per bag into ~/bags/official/release/ for the GitHub
#    release (see fetch_bags.sh for the download side).
# =============================================================================
set -euo pipefail
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
OUT="${BAGS_DIR:-$HOME/bags/official}"
TAG="${RELEASE_TAG:-bags-v1}"
red()   { printf '\033[31m%s\033[0m\n' "$*"; }
green() { printf '\033[32m%s\033[0m\n' "$*"; }
die()   { red "ERROR: $*"; exit 1; }

[ -z "$(git -C "$REPO" status --porcelain -- Code)" ] || die "Code/ has uncommitted changes -- commit them first."
[ "$(pgrep -fc 'ign gazebo' || true)" = 0 ] || die "another Gazebo is running -- close every simulation first."
for w in static dynamic; do [ ! -e "$OUT/$w" ] || die "$OUT/$w already exists -- official bags are never overwritten."; done

COMMIT="$(git -C "$REPO" rev-parse --short HEAD)"
set +u; source /opt/ros/humble/setup.bash; source "$HOME/eece5550_ws/install/setup.bash"; set -u
mkdir -p "$OUT/release"
bash "$REPO/Code/setup/setup_ros2_humble_wsl.sh" --manifest "$OUT/env_manifest.txt" > /dev/null
echo "Recording at commit $COMMIT into $OUT"

for w in static dynamic; do
  echo "== lab_$w (whole route, ~4-6 min) =="
  ROS_DOMAIN_ID=88 IGN_PARTITION="official_$w" \
    ros2 launch tb3_slam_sim record.launch.py world:="lab_$w" out:="$OUT/$w" > "$OUT/record_$w.log" 2>&1 \
    || die "recording lab_$w failed -- see $OUT/record_$w.log"
  grep -q "route finished" "$OUT/record_$w.log" || die "lab_$w: the route did not finish -- see $OUT/record_$w.log"
  topics=$(ros2 bag info "$OUT/$w" | grep -c "Topic: ")
  [ "$topics" = 13 ] || die "lab_$w: $topics topics recorded, expected 13"
  green "lab_$w: $(grep -oE 'route finished.*' "$OUT/record_$w.log")"
done

cd "$OUT"
sha256sum static/*.mcap dynamic/*.mcap > SHA256SUMS
python3 - "$REPO/Code/pipeline/datasets.yaml" "$COMMIT" "$TAG" <<'PY'
import subprocess, sys, datetime, yaml, pathlib
out, commit, tag = sys.argv[1:4]
sums = dict(reversed(l.split()) for l in open("SHA256SUMS"))
bags = {}
for w in ("static", "dynamic"):
    meta = yaml.safe_load(open(f"{w}/metadata.yaml"))["rosbag2_bagfile_information"]
    mcap = next(pathlib.Path(w).glob("*.mcap"))
    bags[w] = {
        "world": f"lab_{w}",
        "folder": f"~/bags/official/{w}",
        "file": str(mcap),
        "sha256": sums[str(mcap)],
        "size_mb": round(mcap.stat().st_size / 1e6, 1),
        "duration_s": round(meta["duration"]["nanoseconds"] / 1e9, 1),
        "messages": meta["message_count"],
    }
doc = {
    "recorded": datetime.date.today().isoformat(),
    "commit": commit,
    "release": tag,
    "environment_manifest": "env_manifest.txt (in the release)",
    "how_to_get": "bash Code/pipeline/fetch_bags.sh  (downloads, unpacks into ~/bags/official, checks SHA-256)",
    "bags": bags,
}
with open(out, "w") as f:
    f.write("# Official rosbags (Stage 1.4) -- written by Code/pipeline/record_official.sh. Never edit by hand.\n")
    yaml.safe_dump(doc, f, sort_keys=False)
PY
for w in static dynamic; do tar -cf "release/$w.tar" "$w"; done
cp SHA256SUMS env_manifest.txt release/
green "Done. datasets.yaml updated; release files in $OUT/release:"
ls -la release | awk 'NR>3{printf "  %-18s %8.1f MB\n", $9, $5/1e6}'
echo "Next: commit Code/pipeline/datasets.yaml, then upload:  gh release create $TAG $OUT/release/* --title 'Official bags ($COMMIT)'"
