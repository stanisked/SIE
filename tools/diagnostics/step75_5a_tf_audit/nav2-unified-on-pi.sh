#!/usr/bin/env bash
# Step 77.3 uses the caller's ROS discovery configuration.
set -eo pipefail
umask 077
audit="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
stage="$(cd -- "$audit/../../.." && pwd)"
source "${SIE_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "${SIE_LD19_SETUP:-$HOME/siee_lidar_ws/install/local_setup.bash}"
export PYTHONPATH="$stage:$stage/ros2/sie_ros2${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1

if systemctl is-active --quiet serial-getty@ttyAMA0.service; then
  printf 'ESP32 UART serial getty is active\n' >&2
  exit 1
fi

mode="${1:-nav2-unified-motor-off}"
trace_flag=()
exploration=()
case "$mode" in
  nav2-unified-motor-off) prefix=step77_3_nav2; flag=--traction-power-disconnected ;;
  explore-apartment) prefix=sie_exploration; flag=--supervised-nav2-motion; exploration=(--explore-apartment) ;;
  nav2-supervised-motion|nav2-traction-trace) prefix=step77_4_nav2; flag=--supervised-nav2-motion ;;
  *) exit 2 ;;
esac
root="$HOME/.local/state/sie/evidence"
mkdir -p "$root"
evidence="$(mktemp -d "$root/$prefix.XXXXXX")"
printf 'Evidence directory: %s\n' "$evidence"
cp -- "$stage/diagnostic-commit.txt" "$stage/bundle-sha256.txt" "$evidence/"
export ROS_LOG_DIR="$evidence/ros_log"
native=()
operational_tf=()
native_path="${SIE_NAV2_NATIVE_TF_AUDIT:-$stage/build-tf-audit/sie_tf_receipts}"
if [[ "$mode" == nav2-unified-motor-off ]]; then
  (cmake -S "$audit" -B "$stage/build-tf-audit" &&
    cmake --build "$stage/build-tf-audit" --target sie_tf_receipts --parallel 2) 2>&1 |
    tee "$evidence/tf-audit-build.log"
  native=("$stage/build-tf-audit/sie_tf_receipts")
elif [[ -x "$native_path" ]]; then
  native=("$native_path")
else
  printf 'Optional native TF observer unavailable.\n' >&2
fi

if [[ "$mode" != nav2-unified-motor-off ]]; then
  if (cmake -S "$audit" -B "$stage/build-live-tf" &&
      cmake --build "$stage/build-live-tf" --target sie_tf_receipts --parallel 2) 2>&1 |
      tee "$evidence/live-tf-build.log"; then
    operational_tf=(--native-live-tf "$stage/build-live-tf/sie_tf_receipts")
  else
    printf 'Native operational TF identity unavailable.\n' >&2
  fi
fi

if [[ "$mode" == nav2-traction-trace ]]; then
  trace_flag=(--traction-trace)
fi

if [[ "$mode" == nav2-supervised-motion || "$mode" == nav2-traction-trace || "$mode" == explore-apartment ]]; then
  if (cmake -S "$audit" -B "$stage/build-nav2-trace" -DSIE_NAV2_PUBLICATION_TRACE=ON &&
      cmake --build "$stage/build-nav2-trace" --target sie_nav2_publication_trace --parallel 2) 2>&1 |
      tee "$evidence/nav2-publication-trace-build.log"; then
    export SIE_NAV2_TRACE_LIBRARY="$stage/build-nav2-trace/libsie_nav2_publication_trace.so"
  else
    printf 'Native publisher tracing unavailable. Command execution is unaffected.\n' >&2
  fi
fi

if [[ "$mode" == nav2-unified-motor-off ]]; then
  printf 'Confirm that traction motor power is physically disconnected. Type MOTOR-OFF to start: '
  IFS= read -r answer
  if [[ "$answer" != MOTOR-OFF ]]; then
    printf 'Physical confirmation absent. Sensor and UART startup skipped.\n' >&2
    exit 2
  fi
fi
cd "$stage"
exec /usr/bin/python3 -m tools.diagnostics.step77_3_nav2 "$evidence" \
  "${native[@]}" "$flag" "${trace_flag[@]}" "${operational_tf[@]}" "${exploration[@]}"
