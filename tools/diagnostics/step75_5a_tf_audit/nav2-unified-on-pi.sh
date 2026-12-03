#!/usr/bin/env bash
# Step 77.3 uses the caller's ROS discovery configuration.
set -eo pipefail
umask 077
audit="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
stage="$(cd -- "$audit/../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$HOME/siee_lidar_ws/install/local_setup.bash"
test "$ROS_DISTRO" = jazzy
export PYTHONPATH="$stage:$stage/ros2/sie_ros2${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1

if systemctl is-active --quiet serial-getty@ttyAMA0.service; then
  printf 'ESP32 UART serial getty is active\n' >&2
  exit 1
fi

mode="${1:-nav2-unified-motor-off}"
trace_flag=()
case "$mode" in
  nav2-unified-motor-off) prefix=step77_3_nav2; flag=--traction-power-disconnected ;;
  nav2-supervised-motion|nav2-traction-trace) prefix=step77_4_nav2; flag=--supervised-nav2-motion; test -t 0 ;;
  *) exit 2 ;;
esac
root="$HOME/.local/state/sie/evidence"
mkdir -p "$root"
evidence="$(mktemp -d "$root/$prefix.XXXXXX")"
printf 'Evidence directory: %s\n' "$evidence"
cp -- "$stage/diagnostic-commit.txt" "$stage/bundle-sha256.txt" "$evidence/"
export ROS_LOG_DIR="$evidence/ros_log"
cmake -S "$audit" -B "$stage/build-tf-audit" 2>&1 | tee "$evidence/tf-audit-configure.log"
cmake --build "$stage/build-tf-audit" --target sie_tf_receipts --parallel 2 2>&1 |
  tee "$evidence/tf-audit-build.log"

if [[ "$mode" == nav2-traction-trace ]]; then
  trace_flag=(--traction-trace)
fi

if [[ "$mode" == nav2-supervised-motion || "$mode" == nav2-traction-trace ]]; then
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
  "$stage/build-tf-audit/sie_tf_receipts" "$flag" "${trace_flag[@]}"
