#!/usr/bin/env bash
# Stage the reviewed Step 76.3 diagnostic. Firmware upload is separate.
set -euo pipefail
umask 077
if [[ $# != 1 || ( "$1" != --traction-power-disconnected && "$1" != --supervised-powered-test ) ]]; then
  printf 'Usage: %s --traction-power-disconnected | --supervised-powered-test\n' "$0" >&2
  exit 2
fi
mode=$1
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(git -C "$here" rev-parse --show-toplevel)"
commit="$(git -C "$repo" rev-parse HEAD)"
archive=$(mktemp /tmp/sie-step76-3.XXXXXX.tar.gz)
trap 'rm -f -- "$archive"' EXIT
git -C "$repo" archive --format=tar.gz --output="$archive" "$commit" -- \
  tools/diagnostics/step76/{execution,fixture,motor_off_v16,unified_uart,qualify_unified}.py \
  ros2/sie_ros2/config/wheel_odometry_v1.yaml \
  ros2/sie_ros2/sie_ros2/{wheel_odometry,wheel_odometry_node,wheel_odometry_uart}.py \
  firmware/esp32/tools/wheel_encoder_telemetry_v1.py \
  vision_core/tools/uart_http_transport.py
read -r digest _ < <(sha256sum "$archive")
host=elwis@100.70.100.29
stage=$(ssh "$host" \
  'umask 077; root="$HOME/.local/state/sie/deployments"; mkdir -p "$root" && mktemp -d "$root/step76_3_v16.XXXXXX"')
[[ "$stage" =~ ^/home/elwis/\.local/state/sie/deployments/step76_3_v16\.[[:alnum:]]{6}$ ]]
scp -- "$archive" "$host:$stage/runner.tar.gz"
ssh -t "$host" "set -e; cd '$stage';
  echo '$digest  runner.tar.gz' | sha256sum -c --strict;
  tar -xzf runner.tar.gz;
  . /opt/ros/jazzy/setup.bash;
  unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_LOCALHOST_ONLY;
  export ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;
  export SIE_STEP76_SOURCE_COMMIT='$commit' SIE_STEP76_ARCHIVE_SHA256='$digest';
  PYTHONPATH=\"\$PWD/ros2/sie_ros2:\$PWD\${PYTHONPATH:+:\$PYTHONPATH}\" \
    /usr/bin/python3 -m tools.diagnostics.step76.qualify_unified '$mode'"
