#!/usr/bin/env bash
# Isolated diagnostic launcher for motor-off navigation inputs.
set -eo pipefail
umask 077
mode="${1:-}"
expected_boot="${2:-}"
if [[ "$mode" == nav2-unified-motor-off || "$mode" == nav2-supervised-motion || "$mode" == nav2-traction-trace || "$mode" == explore-apartment ]]; then
  test -z "$expected_boot"
  audit_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
  exec bash "$audit_dir/nav2-unified-on-pi.sh" "$mode"
fi
case "$mode" in
  status|scan-capture|self-body-filter|self-body-attribution|ld19-mount-v2|ld19-mount-sweep|ld19-mount-v2-map|local-costmap-v2|local-costmap-shutdown|controller-synthetic|controller-live|execution-mock-live) test -z "$expected_boot" ;;
  live|manual|global-plan) [[ -z "$expected_boot" || "$expected_boot" =~ ^[0-9A-F]{16}$ ]] || exit 2 ;;
  *) echo 'Usage: live-on-pi.sh status | ld19-mount-v2 | ld19-mount-sweep | ld19-mount-v2-map | local-costmap-v2 | local-costmap-shutdown | controller-synthetic | controller-live | execution-mock-live' >&2; exit 2 ;;
esac
case "$mode" in
  status|ld19-mount-v2|ld19-mount-v2-map|local-costmap-v2|local-costmap-shutdown|controller-synthetic|controller-live|execution-mock-live) ;;
  ld19-mount-sweep)
    [[ "${SIE_MOUNT_SWEEP_ID:-}" =~ ^[0-9]+_[0-9]+$ ]] || { echo 'Missing sweep ID from laptop launcher' >&2; exit 2; } ;;
  *) echo 'BLOCKED: previous LD19 mount only. The revised mount requires isolated v2 qualification.' >&2; exit 2 ;;
esac
audit_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
stage="$(cd -- "$audit_dir/../../.." && pwd)"
if [[ "$mode" == controller-synthetic ]]; then
  exec bash "$stage/tools/diagnostics/step75_6e/verify-on-pi.sh" "$stage"
fi
if [[ "$mode" == local-costmap-shutdown ]]; then
  exec bash "$stage/tools/diagnostics/step75_6d/verify-shutdown-on-pi.sh" "$stage"
fi
source_checkout=/home/elwis/dev_ws/sie_step75_5a_baseline
baseline=2a00bd80348e8d10d4577e886f354d30e24057c1
test "$(git -C "$source_checkout" rev-parse HEAD)" = "$baseline"
test -z "$(git -C "$source_checkout" status --porcelain)"
source /opt/ros/jazzy/setup.bash
test "$ROS_DISTRO" = jazzy
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$stage/ros2/sie_ros2:$source_checkout/ros2/sie_ros2:$source_checkout${PYTHONPATH:+:$PYTHONPATH}"
printf 'Prerequisites: traction power physically disconnected and motion runners stopped.\n'

if [[ "$mode" != ld19-mount-sweep ]] && systemctl is-active --quiet serial-getty@ttyAMA0.service; then
  printf 'ESP32 UART serial getty is active\n' >&2
  exit 1
fi

if [[ "$mode" == status ]]; then
  exec python3 "$stage/tools/diagnostics/step75_5b_startup.py" \
    "$source_checkout" "$stage/current_boot_status.json"
fi

domain=178
if [[ "$mode" != status ]]; then
  domain=196
fi
if [[ "$mode" == self-body-filter || "$mode" == local-costmap-v2 ]]; then
  nav2_version="$(dpkg-query -W -f='${Version}' ros-jazzy-nav2-costmap-2d)"
  [[ "$nav2_version" == 1.3.14-* ]] || { printf 'Review Nav2 costmap version: %s\n' "$nav2_version"; exit 1; }
  dpkg-query -W ros-jazzy-nav2-costmap-2d ros-jazzy-laser-geometry | tee "$stage/consumer-packages.txt"
fi
if [[ "$mode" == global-plan ]]; then
  for pkg in nav2-msgs nav2-planner nav2-navfn-planner nav2-costmap-2d; do
    version="$(dpkg-query -W -f='${Version}' "ros-jazzy-$pkg")"
    [[ "$version" == 1.3.14-* ]] || { printf '%s requires version 1.3.14: %s\n' "$pkg" "$version"; exit 1; }
    printf '%s %s\n' "$pkg" "$version"
  done | tee "$stage/nav2-packages.txt"
fi
export ROS_DOMAIN_ID="$domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_NAMESPACE
for key in CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; do
  if [[ -n "${!key}" ]]; then
    printf 'Custom DDS profile requires review: %s\n' "$key" >&2
    exit 1
  fi
done
export ROS_LOG_DIR="$stage/ros_log"
record_discovery_settings() {
  local key
  for key in ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY \
      ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_NAMESPACE CYCLONEDDS_URI \
      FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; do
    printf '%s=%s\n' "$key" "${!key-<unset>}"
  done
}
record_discovery_settings > "$stage/launcher-discovery.env"
if [[ "$mode" == controller-live || "$mode" == execution-mock-live ]]; then
  bash "$stage/tools/diagnostics/step75_6e/pi-dependencies.sh" | tee "$stage/controller-packages.txt"
elif [[ "$mode" == local-costmap-v2 ]]; then
  costmap_prefix="$(ros2 pkg prefix nav2_costmap_2d)"
  test "$costmap_prefix" = /opt/ros/jazzy
  cmake -S "$stage/tools/diagnostics/step75_6d" -B "$stage/build-costmap" 2>&1 | tee "$stage/costmap-configure.log"
  cmake --build "$stage/build-costmap" --parallel 2 2>&1 | tee "$stage/costmap-build.log"
  sha256sum "$stage/build-costmap/sie_local_costmap" > "$stage/costmap-executable.sha256"
elif [[ "$mode" != scan-capture && "$mode" != ld19-mount-v2 && "$mode" != ld19-mount-sweep ]]; then
  dpkg-query -W ros-jazzy-rclpy ros-jazzy-rclcpp ros-jazzy-slam-toolbox | tee "$stage/packages.txt"
  test "$(ros2 pkg prefix slam_toolbox)" = /opt/ros/jazzy
  version="$(dpkg-query -W -f='${Version}' ros-jazzy-slam-toolbox)"
  if [[ "$version" != 2.8.5-* ]]; then
    printf 'Jazzy SLAM Toolbox package requires review: %s\n' "$version" >&2
    exit 1
  fi
fi
if ! timeout 8s python3 "$stage/tools/diagnostics/step75_5b_graph_probe.py" | tee "$stage/graph-preflight.json"; then
  printf 'ROS diagnostic domain is occupied or unverified\n' >&2
  exit 1
fi
port=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
test -c "$port" && test -r "$port" && test -w "$port"
devices=("$port")
if [[ "$mode" != ld19-mount-sweep ]]; then
  test "$(readlink -e "$port")" != "$(readlink -e /dev/ttyAMA0)"
  devices+=(/dev/ttyAMA0)
fi
python3 - "${devices[@]}" <<'PY'
from pathlib import Path
import sys

from sie_ros2.wheel_odometry_uart import owners

for port in sys.argv[1:]:
    pids = owners(Path(port).resolve(strict=True))
    if pids:
        raise SystemExit(f"DEVICE_OWNED:{port}:{sorted(pids)}")
PY
ld19_executable="$(
  source "$HOME/siee_lidar_ws/install/local_setup.bash"
  printf '%s/lib/ldlidar_stl_ros2/ldlidar_stl_ros2_node\n' "$(ros2 pkg prefix ldlidar_stl_ros2)"
)"
test -x "$ld19_executable"
if [[ "$mode" != scan-capture && "$mode" != ld19-mount-v2 && "$mode" != ld19-mount-sweep ]]; then
  build_args=()
  if [[ "$mode" == self-body-filter ]]; then
    build_args=(-DSIE_SELF_BODY_CONSUMER_CHECK=ON "-DSIE_SLAM_PREFIX=$(ros2 pkg prefix slam_toolbox)")
  elif [[ "$mode" == self-body-attribution ]]; then
    build_args=(-DSIE_SELF_BODY_ATTRIBUTION=ON "-DSIE_SLAM_PREFIX=$(ros2 pkg prefix slam_toolbox)")
    PYTHONPATH="$stage/tools/diagnostics:$PYTHONPATH" timeout 180s python3 -m step75_6c.self_body_attribution \
      "$stage/attribution_setup.json" "$source_checkout" 2>&1 | tee "$stage/attribution-setup.log"
  fi
  cmake -S "$audit_dir" -B "$stage/build" "${build_args[@]}" 2>&1 | tee "$stage/tf-audit-configure.log"
  cmake --build "$stage/build" --parallel 2 2>&1 | tee "$stage/tf-audit-build.log"
  if [[ "$mode" == self-body-filter ]]; then
    timeout 10s "$stage/build/sie_self_body_consumers" 2>&1 | tee "$stage/self-body-consumers.log"
  fi
fi
ld19_args=(--ros-args -r __node:=siee_ld19 -p product_name:=LDLiDAR_LD19
  -p "port_name:=$port" -p port_baudrate:=230400 -p topic_name:=/sie/lidar/scan_raw
  -p frame_id:=ld19_sensor -p laser_scan_dir:=true -p enable_angle_crop_func:=false -p use_sim_time:=false)
evidence=""
ld19_pid=""
cleanup() {
  local code=$?
  local ld19_exit=0
  trap - EXIT
  trap '' INT TERM HUP
  if [[ -z "$ld19_pid" ]]; then
    printf 'Diagnostic exited before LD19 startup (status %s). Staging: %s\n' "$code" "$stage"
    exit "$code"
  fi
  if [[ -f "$stage/ld19-discovery.env" ]]; then
    diff -u --label launcher --label ld19 "$stage/launcher-discovery.env" "$stage/ld19-discovery.env" \
      > "$stage/ld19-discovery-env.diff" || true
  fi
  if [[ -r "/proc/$ld19_pid/maps" ]]; then
    # Record loaded libraries as observed; the environment alone does not identify a default RMW.
    awk '$6 ~ /\/librmw_[^/]+\.so/ {print $6}' "/proc/$ld19_pid/maps" | sort -u \
      > "$stage/ld19-loaded-rmw.txt" || true
  fi
  if kill -0 "$ld19_pid" 2>/dev/null; then
    kill -INT "$ld19_pid" 2>/dev/null || true
    for _ in {1..20}; do
      kill -0 "$ld19_pid" 2>/dev/null || break
      sleep .2
    done
    if kill -0 "$ld19_pid" 2>/dev/null; then
      printf 'LD19 cleanup escalated to SIGTERM\n'
      kill -TERM "$ld19_pid" 2>/dev/null || true
      for _ in {1..10}; do
        kill -0 "$ld19_pid" 2>/dev/null || break
        sleep .2
      done
      if kill -0 "$ld19_pid" 2>/dev/null; then
        printf 'LD19 cleanup escalated to SIGKILL\n'
        kill -KILL "$ld19_pid" 2>/dev/null || true
      fi
      code=1
    fi
  else
    printf 'LD19 exited before requested cleanup\n'
    code=1
  fi
  wait "$ld19_pid" 2>/dev/null || ld19_exit=$?
  if [[ ( "$mode" == local-costmap-v2 || "$mode" == controller-live || "$mode" == execution-mock-live ) && "$ld19_exit" != 0 && "$ld19_exit" != 130 ]]; then
    echo "LD19 exited with status $ld19_exit"
    code=1
  fi
  if ! timeout 8s python3 "$stage/tools/diagnostics/step75_5b_graph_probe.py" > "$stage/graph-after-ld19.json"; then
    printf 'Final ROS graph not empty or unverified\n' >&2
    code=1
  fi
  if [[ "$mode" != status ]]; then
    if ! python3 - "${devices[@]}" > "$stage/device-owners-after-shutdown.json" <<'PY_DEVICE'
from pathlib import Path
import json
import sys
from sie_ros2.wheel_odometry_uart import owners

devices = {name: sorted(owners(Path(name).resolve(strict=True))) for name in sys.argv[1:]}
print(json.dumps(devices, indent=2))
sys.exit(any(devices.values()))
PY_DEVICE
    then
      code=1
    fi
  fi
  if [[ ( "$mode" == ld19-mount-v2 || "$mode" == ld19-mount-sweep ) && -n "$evidence" ]]; then
    if ! (
      cp -- "$stage/ld19.log" "$stage/graph-after-ld19.json" "$stage/device-owners-after-shutdown.json" "$evidence/" &&
      printf '{"launcher_exit_code":%s}\n' "$code" > "$evidence/launcher_result.json" &&
      cd -- "$evidence" &&
      find . -maxdepth 1 -type f ! -name 'SHA256SUMS.txt' ! -name '.SHA256SUMS.new' -print0 |
        sort -z | xargs -0 sha256sum -- > .SHA256SUMS.new &&
      mv -- .SHA256SUMS.new SHA256SUMS.txt
    ); then
      printf 'Mount v2 shutdown evidence could not be finalized\n' >&2
      code=1
    fi
  fi
  if [[ "$mode" == local-costmap-v2 || "$mode" == controller-live || "$mode" == execution-mock-live ]]; then
    printf '{"launcher_exit_code":%s,"ld19_exit_code":%s}\n' "$code" "$ld19_exit" > "$stage/launcher_result.json"
  fi
  printf 'Diagnostic staging and LD19 logs: %s\n' "$stage"
  exit "$code"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
if [[ "$mode" == ld19-mount-v2 ]]; then
  PYTHONPATH="$stage/tools/diagnostics:$PYTHONPATH" python3 -m step75_4v2.qualification \
    "$stage/ld19-mount-v2-survey.json"
fi
if [[ "$mode" == ld19-mount-v2 || "$mode" == ld19-mount-sweep ]]; then
  sha256sum "$ld19_executable" > "$stage/ld19-executable.sha256"
  printf '%q ' "$ld19_executable" "${ld19_args[@]}" > "$stage/ld19-launch-command.txt"
  printf '\n' >> "$stage/ld19-launch-command.txt"
fi

(
  source "$HOME/siee_lidar_ws/install/local_setup.bash"
  record_discovery_settings > "$stage/ld19-discovery.env"
  exec setsid env --default-signal=INT "$ld19_executable" "${ld19_args[@]}"
) > "$stage/ld19.log" 2>&1 &
ld19_pid=$!
if [[ "$mode" == ld19-mount-v2 || "$mode" == ld19-mount-sweep ]]; then
  evidence_root="$HOME/.local/state/sie/evidence"
  mkdir -p "$evidence_root"
  if [[ "$mode" == ld19-mount-sweep ]]; then
    evidence="$evidence_root/step75_ld19_sweep_$SIE_MOUNT_SWEEP_ID"
    mkdir -- "$evidence"
    capture_mode=(--sweep)
  else
    evidence="$(mktemp -d "$evidence_root/step75_ld19_mount_v2.XXXXXX")"
    capture_mode=("$stage/ld19-mount-v2-survey.json")
  fi
  printf 'LD19 mount v2 evidence directory: %s\n' "$evidence"
  cp -- "$stage/launcher-discovery.env" "$stage/ld19-executable.sha256" "$stage/diagnostic-commit.txt" \
    "$stage/ld19-launch-command.txt" "$evidence/"
  PYTHONPATH="$stage/tools/diagnostics:$PYTHONPATH" python3 -m step75_4v2.capture \
    "$source_checkout" "$evidence" "$stage/ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v2.json" \
    "${capture_mode[@]}"
elif [[ "$mode" == scan-capture ]]; then
  evidence_root="$HOME/.local/state/sie/evidence"
  mkdir -p "$evidence_root"
  evidence="$(mktemp -d "$evidence_root/step75_6c_self_body.XXXXXX")"
  printf 'Raw scan evidence directory: %s\n' "$evidence"
  PYTHONPATH="$stage/tools/diagnostics:$PYTHONPATH" \
    python3 -m step75_6c.self_body_capture "$source_checkout" "$evidence" 2>&1 | tee "$stage/scan-capture.log"
else
  diagnostic=(python3 "$stage/tools/diagnostics/step75_5a_slam.py" "$mode"
    --domain "$ROS_DOMAIN_ID" --source "$source_checkout"
    --tf-audit-executable "$stage/build/sie_tf_receipts")
  if [[ -n "$expected_boot" ]]; then
    diagnostic+=(--expected-boot "$expected_boot")
  fi
  if [[ "$mode" == self-body-attribution ]]; then
    diagnostic+=(--attribution-setup "$stage/attribution_setup.json" --attribution-reader "$stage/build/sie_mapper_attribution")
  fi
  if [[ "$mode" == ld19-mount-v2-map || "$mode" == local-costmap-v2 || "$mode" == controller-live || "$mode" == execution-mock-live ]]; then
    "${diagnostic[@]}"
  else
    "${diagnostic[@]}" 2>&1 | tee "$stage/$mode.log"
  fi
fi
