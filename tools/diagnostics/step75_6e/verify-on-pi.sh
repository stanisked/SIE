#!/usr/bin/env bash
# Jazzy synthetic verification. Entered before any serial or device checks.
set -eo pipefail
umask 077
stage="$1"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_NAMESPACE
for key in CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; do
  if [[ -n "${!key}" ]]; then
    printf 'Custom DDS profile requires review: %s\n' "$key" >&2
    exit 1
  fi
done
evidence="$(mktemp -d "$stage/controller-synthetic-evidence.XXXXXX")"
export PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$evidence/ros_log"
printf 'Synthetic Controller Server evidence: %s\n' "$evidence"
cp "$stage/diagnostic-commit.txt" "$evidence/"
cd "$stage"
status=0
bash tools/diagnostics/step75_6e/pi-dependencies.sh | tee "$evidence/packages.txt" || status=$?
if [[ "$status" == 0 ]]; then
  python3 -m tools.diagnostics.step75_6e.synthetic "$evidence" 2>&1 | tee "$evidence/probe.log" || status=$?
fi
printf '{"launcher_exit_code":%s}\n' "$status" > "$evidence/launcher_result.json"
(
  cd "$evidence"
  find . -type f ! -name SHA256SUMS.txt -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS.txt
)
exit "$status"
