#!/usr/bin/env bash
# Use the reviewed commit on the laptop and the unchanged Pi baseline checkout.
set -euo pipefail
mode="${1:-}"
boot="${2:-}"
case "$mode" in
  status|scan-capture|self-body-filter|self-body-attribution|ld19-mount-v2|ld19-mount-sweep|ld19-mount-v2-map|local-costmap-v2|local-costmap-shutdown|controller-synthetic|controller-live|execution-mock-live|nav2-unified-motor-off|nav2-supervised-motion|nav2-traction-trace|explore-apartment) [[ $# -eq 1 ]] || exit 2 ;;
  live|manual|global-plan)
    [[ $# -eq 1 || ( $# -eq 2 && "$boot" =~ ^[0-9A-F]{16}$ ) ]] || exit 2 ;;
  *) echo "Usage: $0 status | ld19-mount-v2 | ld19-mount-sweep | ld19-mount-v2-map | local-costmap-v2 | local-costmap-shutdown | controller-synthetic | controller-live | execution-mock-live | nav2-unified-motor-off | nav2-supervised-motion | nav2-traction-trace | explore-apartment" >&2; exit 2 ;;
esac
case "$mode" in
  status|ld19-mount-v2|ld19-mount-sweep|ld19-mount-v2-map|local-costmap-v2|local-costmap-shutdown|controller-synthetic|controller-live|execution-mock-live|nav2-unified-motor-off|nav2-supervised-motion|nav2-traction-trace|explore-apartment) ;;
  *) echo 'BLOCKED: previous LD19 mount only. The revised mount requires isolated v2 qualification.' >&2; exit 2 ;;
esac
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(git -C "$here" rev-parse --show-toplevel)"
head="$(git -C "$repo" rev-parse HEAD)"
audit=tools/diagnostics/step75_5a_tf_audit
wheel_runtime=(ros2/sie_ros2/sie_ros2/{__init__,wheel_odometry,wheel_odometry_node,wheel_odometry_uart}.py)
planning=()
if [[ "$mode" == nav2-unified-motor-off || "$mode" == nav2-supervised-motion || "$mode" == nav2-traction-trace || "$mode" == explore-apartment ]]; then
  planning=(tools/diagnostics/slam_scan_geometry.py tools/diagnostics/step77_3_nav2.py "$audit/nav2-unified-on-pi.sh"
            tools/diagnostics/step76/{execution,fixture,motor_off_v16,nav2,read_traction_trace,tf_authority,unified_uart}.py
            tools/diagnostics/step75_6b tools/diagnostics/step75_6d tools/diagnostics/step75_6e
            tools/diagnostics/step75_4v2/qualification.py
            tools/diagnostics/step75_6c/self_body_scan.py
            ros2/sie_ros2/config/wheel_odometry_v1.yaml
            ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v{1,2}.json
            firmware/esp32/tools/wheel_encoder_telemetry_v1.py
            vision_core/tools/uart_http_transport.py)
  if [[ "$mode" == nav2-supervised-motion || "$mode" == nav2-traction-trace || "$mode" == explore-apartment ]]; then
    planning+=(tools/diagnostics/step77_4_motion.py "$audit/nav2_publication_trace.cpp")
  fi
  if [[ "$mode" == explore-apartment ]]; then
    planning+=(tools/diagnostics/{exploration_mission,step80_experience,step80_lattice,step80_maneuvers,step81_route,step81_spin,step84_space,step84_strategy}.py sie/__init__.py sie/contracts/{motion_recovery,maneuver}.py sie/world_state/updater.py
              sie/task_evaluator/evaluator.py sie/decision_engine/engine.py)
  fi
elif [[ "$mode" == ld19-mount-v2 || "$mode" == ld19-mount-sweep ]]; then
  planning=(ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v2.json
            tools/diagnostics/step75_4v2/{capture.py,qualification.py,review_sweep.py}
            tools/diagnostics/step75_6c/self_body_scan.py)
elif [[ "$mode" == ld19-mount-v2-map ]]; then
  planning=(ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v2.json
            tools/diagnostics/step75_4v2/qualification.py)
elif [[ "$mode" == local-costmap-v2 || "$mode" == local-costmap-shutdown || "$mode" == controller-* || "$mode" == execution-mock-live ]]; then
  planning=(ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v2.json
            tools/diagnostics/step75_4v2/qualification.py
            tools/diagnostics/step75_6b/{__init__.py,diagnostic.py,mount_v2_map.py,recorded_grid.py,review_plot.py}
            tools/diagnostics/step75_6c/self_body_scan.py
            tools/diagnostics/step75_6d)
  if [[ "$mode" == controller-* || "$mode" == execution-mock-live ]]; then
    planning+=(tools/diagnostics/step75_6e)
  fi
  if [[ "$mode" == execution-mock-live ]]; then
    planning+=(tools/diagnostics/step76)
  fi
elif [[ "$mode" == scan-capture ]]; then
  planning=(tools/diagnostics/step75_6c/{self_body_capture.py,self_body_scan.py,self_body_geometry_v1.json})
elif [[ "$mode" == self-body-filter ]]; then
  planning=("$audit/self_body_consumers.cpp"
            tools/diagnostics/step75_6b/{__init__.py,recorded_grid.py}
            tools/diagnostics/step75_6c/{self_body_filter.py,self_body_filter_v1.json,self_body_geometry_v1.json,self_body_live.py,self_body_scan.py})
elif [[ "$mode" == self-body-attribution ]]; then
  planning=(tools/diagnostics/step75_6b/{__init__.py,recorded_grid.py}
            tools/diagnostics/step75_6c/{self_body_geometry_v1.json,self_body_scan.py,self_body_attribution.py,attribution_session.py,mapper_attribution.cpp})
elif [[ "$mode" == global-plan ]]; then
  planning=(tools/diagnostics/step75_6b/{__init__.py,diagnostic.py,planner.yaml,recorded_grid.py,review_plot.py}
            tools/diagnostics/step75_6c)
fi
if [[ "$mode" == nav2-supervised-motion || "$mode" == nav2-traction-trace || "$mode" == explore-apartment ]]; then
  printf 'Staging committed source %s\n' "$head"
else
  git -C "$repo" diff --exit-code "$head" -- "$audit" tools/diagnostics/step75_5a_slam.py \
    tools/diagnostics/step75_5b_graph_probe.py tools/diagnostics/step75_5b_startup.py \
    tools/diagnostics/step75_5c_manual.py \
    ros2/sie_ros2/config/diagnostics/slam_toolbox_async_v1.yaml "${wheel_runtime[@]}" "${planning[@]}"
fi
stage="$(mktemp -d)"
trap 'rm -rf -- "$stage"' EXIT
git -C "$repo" archive --format=tar.gz -o "$stage/bundle.tar.gz" "$head" -- \
  "$audit/CMakeLists.txt" "$audit/tf_receipts.cpp" "$audit/live-on-pi.sh" \
  tools/diagnostics/step75_5a_slam.py tools/diagnostics/step75_5b_graph_probe.py \
  tools/diagnostics/step75_5b_startup.py tools/diagnostics/step75_5c_manual.py \
  ros2/sie_ros2/config/diagnostics/slam_toolbox_async_v1.yaml "${wheel_runtime[@]}" "${planning[@]}"
read -r digest _ < <(sha256sum "$stage/bundle.tar.gz")
host="${SIE_PI_SSH_TARGET:-elwis@100.70.100.29}"
remote_name=".sie_step75_5b_${mode}_$(date +%s)_$$.tar.gz"
sweep_id="$(date +%s)_$$"
scp -- "$stage/bundle.tar.gz" "$host:$remote_name"

remote_script='set -e -o pipefail
umask 077
archive="$HOME/$1"
printf "%s  %s\n" "$2" "$archive" | sha256sum --check --strict
root="$HOME/.local/state/sie/deployments"
mkdir -p "$root"
stage="$(mktemp -d "$root/step75_5b_$3.XXXXXX")"
mv -- "$archive" "$stage/bundle.tar.gz"
printf "%s\n" "$5" > "$stage/diagnostic-commit.txt"
tar --no-same-owner --no-same-permissions -xzf "$stage/bundle.tar.gz" -C "$stage"
if [[ "$3" == explore-apartment ]]; then
  printf "%s\n" "$2" > "$stage/bundle-sha256.txt"
  printf "Exploration deployment directory: %s\n" "$stage"
  export SIE_SPATIAL_EXPERIENCE="$7" SIE_MANEUVER_EXECUTION="$8" SIE_ROTATION_PRIMITIVES="$9"
  exec bash "$stage/tools/diagnostics/step75_5a_tf_audit/live-on-pi.sh" "$3"
fi
if [[ "$3" == nav2-unified-motor-off || "$3" == nav2-supervised-motion || "$3" == nav2-traction-trace ]]; then
  printf "%s\n" "$2" > "$stage/bundle-sha256.txt"
  printf "Staged only. In your existing Pi ROS shell run:\n  bash %q %q\n" \
    "$stage/tools/diagnostics/step75_5a_tf_audit/live-on-pi.sh" "$3"
  exit 0
fi
printf "Step 75.5b staging directory: %s\n" "$stage"
export SIE_MOUNT_SWEEP_ID="$6"
exec bash "$stage/tools/diagnostics/step75_5a_tf_audit/live-on-pi.sh" "$3" "$4"'
experience=0
[[ ${SIE_SPATIAL_EXPERIENCE:-0} == 1 ]] && experience=1
maneuvers=0
[[ ${SIE_MANEUVER_EXECUTION:-0} == 1 ]] && maneuvers=1
rotation=0
[[ ${SIE_ROTATION_PRIMITIVES:-0} == 1 ]] && rotation=1
ssh -t "$host" "bash -c '$remote_script' -- '$remote_name' '$digest' '$mode' '$boot' '$head' '$sweep_id' '$experience' '$maneuvers' '$rotation'"
if [[ "$mode" == ld19-mount-sweep ]]; then
  umask 077
  local_root="${XDG_STATE_HOME:-$HOME/.local/state}/sie/evidence"
  mkdir -p "$local_root"
  local_run="$(mktemp -d "$local_root/ld19-sweep.XXXXXX")"
  evidence_name="step75_ld19_sweep_$sweep_id"
  echo "Copying the completed run from the Pi to $local_run"
  scp -r -- "$host:.local/state/sie/evidence/$evidence_name" "$local_run/"
  cd -- "$local_run/$evidence_name"
  sha256sum --check --strict SHA256SUMS.txt
  tar -xzf "$stage/bundle.tar.gz" -C "$stage" tools/diagnostics/step75_4v2/review_sweep.py
  python3 "$stage/tools/diagnostics/step75_4v2/review_sweep.py" scan_raw.jsonl raw_scan_sweep.svg
  printf 'Open on the laptop: %s/raw_scan_sweep.svg\n' "$PWD"
fi
