#!/usr/bin/env bash
# Run on Pi from the reviewed checkout. This fixture uses no serial devices.
set -eo pipefail
if [[ "${1:-}" == --laptop ]]; then
    cd "$(git rev-parse --show-toplevel)"
    domain="${2:?Specify an unused ROS domain on the Pi}"
    [[ "$domain" =~ ^[0-9]+$ ]]
    suite="${3:-recovery}"
    [[ "$suite" == recovery || "$suite" == step80 ]]
    commit=$(git rev-parse HEAD)
    stage=$(mktemp -d)
    trap 'rm -rf -- "$stage"' EXIT
    bundle="sie-jazzy-$commit-${stage##*.}.tar.gz"
    git archive --format=tar.gz -o "$stage/$bundle" "$commit" -- \
        tools/diagnostics ros2/sie_ros2 firmware/esp32/tools vision_core sie
    read -r digest _ < <(sha256sum "$stage/$bundle")
    host="${SIE_PI_SSH_TARGET:-elwis@100.70.100.29}"
    scp "$stage/$bundle" "$host:$bundle"
    ssh -T "$host" bash -s -- "$bundle" "$digest" "$commit" "$domain" "$suite" <<'REMOTE'
set -e
printf '%s  %s\n' "$2" "$1" | sha256sum -c --strict
checkout=$(mktemp -d "$HOME/sie-jazzy-fixture.XXXXXX")
tar -xzf "$1" -C "$checkout"
cd "$checkout"
SIE_FIXTURE_COMMIT="$3" ROS_DOMAIN_ID="$4" SIE_JAZZY_SUITE="$5" bash tools/diagnostics/step75_5a_tf_audit/verify-goal-recovery-jazzy.sh
REMOTE
    exit
fi
if [[ -z "${SIE_FIXTURE_COMMIT:-}" ]]; then
    cd "$(git rev-parse --show-toplevel)"
fi
source /opt/ros/jazzy/setup.bash
: "${ROS_DOMAIN_ID:?Choose an unused ROS domain for the synthetic fixture}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
umask 077
out=$(mktemp -d "${TMPDIR:-/tmp}/sie-jazzy-goal-recovery.XXXXXX")
printf 'Evidence: %s\n' "$out"
export ROS_LOG_DIR="$out/ros"
export PYTHONPATH="$PWD:$PWD/ros2/sie_ros2${PYTHONPATH:+:$PYTHONPATH}"
export SIE_TF_RECEIVER="$out/build/sie_tf_receipts"
{
    if [[ -n "${SIE_FIXTURE_COMMIT:-}" ]]; then
        printf 'Verified staged Git archive from %s\n' "$SIE_FIXTURE_COMMIT"
    else
        git rev-parse HEAD
        git status --short --untracked-files=no
    fi
    uname -sm
    printf 'ROS_DISTRO=%s ROS_DOMAIN_ID=%s\n' "$ROS_DISTRO" "$ROS_DOMAIN_ID"
    dpkg-query -W ros-jazzy-rclcpp ros-jazzy-rclpy ros-jazzy-nav2-msgs
} > "$out/source-and-environment.txt"
cmake -S tools/diagnostics/step75_5a_tf_audit -B "$out/build" 2>&1 | tee "$out/configure.log"
cmake --build "$out/build" --target sie_tf_receipts -j2 2>&1 | tee "$out/build.log"
tests=(ros2/sie_ros2/test/{test_step77_jazzy_runtime,test_step77_tf_authority,test_step77_4_motion,test_exploration_mission,test_step78_recovery_policy,test_step76_unified_uart}.py)
if [[ "${SIE_JAZZY_SUITE:-recovery}" == step80 ]]; then
    tests+=(ros2/sie_ros2/test/test_step80_{experience,lattice}.py)
fi
/usr/bin/python3 -m pytest -v "${tests[@]}" 2>&1 | tee "$out/test.log"
if [[ "${SIE_JAZZY_SUITE:-recovery}" == step80 ]]; then
    dpkg-query -W ros-jazzy-nav2-{planner,controller,navfn-planner,regulated-pure-pursuit-controller,smac-planner} \
        > "$out/nav2-versions.txt" || true
    /usr/bin/python3 -m tools.diagnostics.step80_native_probe "$out/navfn"
    if share=$(ros2 pkg prefix --share nav2_smac_planner); then
        primitive="$share/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json"
        if [[ -f "$primitive" ]]; then
            printf '%s  %s\n' 105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9 "$primitive" \
                | sha256sum -c --strict | tee "$out/primitive-checksum.txt"
            /usr/bin/python3 -m tools.diagnostics.step80_native_probe "$out/lattice" --primitives "$primitive"
        else
            printf '%s\n' 'BLOCKED: No installed 5 cm differential primitive set.' | tee "$out/lattice-status.txt"
        fi
    else
        printf '%s\n' 'BLOCKED: Jazzy Smac planner package unavailable.' | tee "$out/lattice-status.txt"
    fi
fi
(
    cd "$out"
    if [[ "${SIE_JAZZY_SUITE:-recovery}" == step80 ]]; then
        find . -path ./build -prune -o -type f ! -name SHA256SUMS.txt -print0 \
            | sort -z | xargs -0 sha256sum > SHA256SUMS.txt
    else
        sha256sum source-and-environment.txt configure.log build.log test.log > SHA256SUMS.txt
    fi
    sha256sum -c --strict SHA256SUMS.txt
)
