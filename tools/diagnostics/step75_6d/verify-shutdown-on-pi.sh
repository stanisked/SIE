#!/usr/bin/env bash
# Sensor-free test. The dispatcher enters here before any device handling.
set -eo pipefail
umask 077
stage="$1"
source /opt/ros/jazzy/setup.bash
test "$ROS_DISTRO" = jazzy
test "$(ros2 pkg prefix nav2_costmap_2d)" = /opt/ros/jazzy
nav2_version="$(dpkg-query -W -f='${Version}' ros-jazzy-nav2-costmap-2d)"
[[ "$nav2_version" == 1.3.14-* ]] || { printf 'Review Nav2 costmap version: %s\n' "$nav2_version"; exit 1; }

export ROS_DOMAIN_ID=198 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_NAMESPACE
for key in CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; do
  if [[ -n "${!key}" ]]; then
    printf 'Custom DDS profile requires review: %s\n' "$key" >&2
    exit 1
  fi
done
evidence="$(mktemp -d "$stage/shutdown-evidence.XXXXXX")"
export PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$evidence/ros_log"
printf 'Synthetic shutdown evidence: %s\n' "$evidence"
printf '%s\n' "$nav2_version" > "$evidence/nav2-package-version.txt"
cp "$stage/diagnostic-commit.txt" "$evidence/"
cd "$stage"
cmake -S tools/diagnostics/step75_6d -B build-costmap 2>&1 | tee "$evidence/configure.log"
cmake --build build-costmap --parallel 2 2>&1 | tee "$evidence/build.log"
sha256sum build-costmap/sie_local_costmap > "$evidence/costmap-executable.sha256"
status=0
python3 -m tools.diagnostics.step75_6d.shutdown_probe "$evidence" 2>&1 | tee "$evidence/probe.log" || status=$?
printf '{"launcher_exit_code":%s}\n' "$status" > "$evidence/launcher_result.json"
(
  cd "$evidence"
  find . -type f ! -name SHA256SUMS.txt -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS.txt
)
exit "$status"
