#!/usr/bin/env bash
set -euo pipefail
umask 077
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(git -C "$here" rev-parse --show-toplevel)"
mode="${1:-}"
host=elwis@100.70.100.29
source_dir=/home/elwis/.local/state/sie/evidence/step75_5a_w1gh2dc1

if [[ "$mode" == transfer && $# -eq 2 ]]; then
  mkdir -p -- "$2"
  local_copy="$(mktemp -d "$2/step75_6b_recorded_map.XXXXXX")"
  printf 'Local evidence copy: %s\n' "$local_copy"
  scp -- "$host:$source_dir/SHA256SUMS.txt" "$host:$source_dir/final_occupancy_grid.json" "$local_copy/"
  python3 "$here/recorded_grid.py" "$local_copy" \
    --geometry "$repo/ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json"
  exit
fi
deployment=""
case "$mode" in
  run) [[ $# -eq 1 ]] || exit 2 ;;
  run-v2)
    [[ $# -le 2 ]] || exit 2
    deployment="${2:-}"
    if [[ -n "$deployment" && ! "$deployment" =~ ^/home/elwis/\.local/state/sie/deployments/step75_5b_ld19-mount-v2-map\.[A-Za-z0-9]+$ ]]; then
      printf 'Expected the Pi deployment directory printed by v2 mapping\n' >&2
      exit 2
    fi ;;
  *) printf 'Usage: %s transfer LOCAL_PARENT_DIR | run | run-v2 [PI_MAPPING_DEPLOYMENT]\n' "$0" >&2; exit 2 ;;
esac

head="$(git -C "$repo" rev-parse HEAD)"
files=(tools/diagnostics/step75_6b
       tools/diagnostics/step75_5b_graph_probe.py
       ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json)
git -C "$repo" diff --exit-code HEAD -- "${files[@]}"
stage="$(mktemp -d)"
trap 'rm -rf -- "$stage"' EXIT
git -C "$repo" archive --format=tar.gz -o "$stage/bundle.tar.gz" "$head" -- "${files[@]}"
read -r digest _ < <(sha256sum "$stage/bundle.tar.gz")
remote_name=".sie_step75_6b_$(date +%s)_$$.tar.gz"
scp -- "$stage/bundle.tar.gz" "$host:$remote_name"

remote_script='set -eo pipefail
umask 077
archive="$HOME/$1"
printf "%s  %s\n" "$2" "$archive" | sha256sum --check --strict
root="$HOME/.local/state/sie/deployments"
mkdir -p "$root"
stage="$(mktemp -d "$root/step75_6b_offline.XXXXXX")"
mv -- "$archive" "$stage/bundle.tar.gz"
printf "%s\n" "$3" > "$stage/diagnostic-commit.txt"
tar --no-same-owner --no-same-permissions -xzf "$stage/bundle.tar.gz" -C "$stage"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=196 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_NAMESPACE
export ROS_LOG_DIR="$stage/ros_log"
printf "Recorded-map planning deployment: %s\n" "$stage"
args=()
if [[ "$4" == run-v2 ]]; then
  args+=(--ld19-mount-v2)
  if [[ -n "$5" ]]; then
    args+=(--deployment "$5")
  fi
fi
exec python3 "$stage/tools/diagnostics/step75_6b/diagnostic.py" "${args[@]}"'
ssh -t "$host" "bash -c '$remote_script' -- '$remote_name' '$digest' '$head' '$mode' '$deployment'"
