#!/usr/bin/env bash
# =============================================================================
# EECE 5550 -- Stage 6.2: record the two Level 3 bags (once, on the reference machine).
#
#   bash Code/pipeline/record_level3.sh            # ~20 min: lab_random, then the corridor
#   bash Code/pipeline/record_level3.sh corridor   # only one of them (random | corridor)
#   BAGS_DIR=<folder> ALLOW_DIRTY=1 ...            # rehearsal: another folder, uncommitted code allowed
#
# random    the lab with 3 randomly wandering obstacles, same route as the official bags; all sensors + /mover/<name>
# corridor  20 m x 2 m corridor, to the far end and back; without the camera (no posters on the walls: lidar configs only)
# Both worlds: Code/tb3_slam_sim/tools/level3_worlds.py. The official bags in ~/bags/official are never touched.
#
# Like record_official.sh: refuses to start with uncommitted changes in Code/ (the bag is labelled with its commit), with
# another Gazebo running, or if the bag exists already. Checks the bag, then writes ~/bags/level3/SHA256SUMS and
# Code/pipeline/datasets_level3.yaml.
# =============================================================================
set -euo pipefail
REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
OUT="${BAGS_DIR:-$HOME/bags/level3}"
WORLDS=("${@:-random corridor}"); read -ra WORLDS <<< "${WORLDS[*]}"
die() { printf '\033[31mERROR: %s\033[0m\n' "$*"; exit 1; }

[ "${ALLOW_DIRTY:-0}" = 1 ] || [ -z "$(git -C "$REPO" status --porcelain -- Code)" ] \
  || die "Code/ has uncommitted changes -- commit them first."
[ "$(pgrep -fc 'ign gazebo' || true)" = 0 ] || die "another Gazebo is running -- close every simulation first."
for w in "${WORLDS[@]}"; do
  [[ "$w" = random || "$w" = corridor ]] || die "unknown world $w (random | corridor)"
  [ ! -e "$OUT/$w" ] || die "$OUT/$w already exists -- recordings are never overwritten."
done
COMMIT="$(git -C "$REPO" rev-parse --short HEAD)"
[ -z "$(git -C "$REPO" status --porcelain -- Code)" ] || COMMIT="$COMMIT (uncommitted changes in Code/)"
set +u; source /opt/ros/humble/setup.bash; source "$HOME/eece5550_ws/install/setup.bash"; set -u
mkdir -p "$OUT"
echo "Recording at commit $COMMIT into $OUT"

for w in "${WORLDS[@]}"; do
  if [ "$w" = random ]; then ARGS=(world:=lab_random); N=16
  else ARGS=(world:=corridor route:=corridor_route.yaml x:=1.2 y:=1.0 camera:=false); N=9; fi
  echo "== $w ($(date +%H:%M), ~5-10 min)"
  ROS_DOMAIN_ID=88 IGN_PARTITION="level3_$w" \
    ros2 launch tb3_slam_sim record.launch.py "${ARGS[@]}" out:="$OUT/$w" > "$OUT/record_$w.log" 2>&1 \
    || die "recording $w failed -- see $OUT/record_$w.log"
  grep -q "route finished" "$OUT/record_$w.log" || die "$w: the route did not finish -- see $OUT/record_$w.log"
  topics=$(ros2 bag info "$OUT/$w" | grep -c "Topic: ")
  [ "$topics" = "$N" ] || die "$w: $topics topics recorded, expected $N"
  echo "   $(grep -oE 'route finished.*' "$OUT/record_$w.log")"
  grep -oE 'random obstacles: .*' "$OUT/record_$w.log" | sed 's/^/   /' || true
done

cd "$OUT"
sha256sum */*.mcap > SHA256SUMS
DATASETS="$REPO/Code/pipeline/datasets_level3.yaml"
[ "$OUT" = "$HOME/bags/level3" ] || DATASETS="$OUT/datasets_level3.yaml"        # a rehearsal leaves the repo alone
python3 - "$DATASETS" "$COMMIT" "${WORLDS[@]}" <<'PY'
import datetime, pathlib, sys, yaml
out, commit, new = pathlib.Path(sys.argv[1]), sys.argv[2], sys.argv[3:]
sums = dict(reversed(l.split()) for l in open("SHA256SUMS"))
doc = yaml.safe_load(out.read_text()) if out.exists() else {"bags": {}}
for w in new:
    meta = yaml.safe_load(open(f"{w}/metadata.yaml"))["rosbag2_bagfile_information"]
    mcap = next(pathlib.Path(w).glob("*.mcap"))
    doc["bags"][w] = {"folder": f"~/bags/level3/{w}", "recorded": datetime.date.today().isoformat(), "commit": commit,
                      "sha256": sums[str(mcap)], "size_mb": round(mcap.stat().st_size / 1e6, 1),
                      "duration_s": round(meta["duration"]["nanoseconds"] / 1e9, 1), "messages": meta["message_count"]}
with open(out, "w") as f:
    f.write("# Level 3 rosbags (Stage 6.2) -- written by Code/pipeline/record_level3.sh. Never edit by hand.\n")
    yaml.safe_dump(doc, f, sort_keys=False)
PY
echo "Done: $OUT/SHA256SUMS and $DATASETS"
