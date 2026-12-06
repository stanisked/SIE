#!/usr/bin/env bash
# Run on Pi from the reviewed checkout. This fixture uses no serial devices.
set -eo pipefail
if [[ "${1:-}" == --laptop ]]; then
    cd "$(git rev-parse --show-toplevel)"
    domain="${2:?Specify an unused ROS domain on the Pi}"
    [[ "$domain" =~ ^[0-9]+$ ]]
    suite="${3:-recovery}"
    [[ "$suite" == recovery || "$suite" == step80 || "$suite" == step80-integrated || "$suite" == step81 || "$suite" == step81-spin || "$suite" == step82 || "$suite" == step84 || "$suite" == step84-maneuvers || "$suite" == step86 ]]
    commit=$(git rev-parse HEAD)
    stage=$(mktemp -d)
    trap 'rm -rf -- "$stage"' EXIT
    bundle="sie-jazzy-$commit-${stage##*.}.tar.gz"
    git archive --format=tar.gz -o "$stage/$bundle" "$commit" -- \
        tools/diagnostics ros2/sie_ros2 firmware/esp32/tools vision_core sie
    read -r digest _ < <(sha256sum "$stage/$bundle")
    host="${SIE_PI_SSH_TARGET:-elwis@100.70.100.29}"
    recorded=-
    recorded_digest=-
    if [[ "$suite" == step80-integrated ]]; then
        recorded="${bundle%.tar.gz}-recorded.json"
        PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" python3 -m tools.diagnostics.step80_recorded \
            "${SIE_STEP80_EVIDENCE:-$HOME/SIEE_evidence/sie_exploration.r4F1gY}" "$stage/$recorded"
        read -r recorded_digest _ < <(sha256sum "$stage/$recorded")
        scp "$stage/$recorded" "$host:$recorded"
    elif [[ "$suite" == step81* || "$suite" == step84-maneuvers ]]; then
        recorded="${bundle%.tar.gz}-state303.json"
        PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" python3 -m tools.diagnostics.step81_recorded \
            "${SIE_STEP81_EVIDENCE:-$HOME/SIEE_evidence/sie-jazzy-goal-recovery.Ke9vNP}" "$stage/$recorded"
        read -r recorded_digest _ < <(sha256sum "$stage/$recorded")
        scp "$stage/$recorded" "$host:$recorded"
    fi
    scp "$stage/$bundle" "$host:$bundle"
    ssh -T "$host" bash -s -- "$bundle" "$digest" "$commit" "$domain" "$suite" "$recorded" "$recorded_digest" <<'REMOTE'
set -e
printf '%s  %s\n' "$2" "$1" | sha256sum -c --strict
checkout=$(mktemp -d "$HOME/sie-jazzy-fixture.XXXXXX")
tar -xzf "$1" -C "$checkout"
if [[ "$6" != - ]]; then
    printf '%s  %s\n' "$7" "$6" | sha256sum -c --strict
    if [[ "$5" == step81* || "$5" == step84-maneuvers ]]; then
        mv -- "$6" "$checkout/state303-route.json"
    else
        mv -- "$6" "$checkout/recorded-states.json"
    fi
fi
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
export PYTHONPATH="$PWD:$PWD/ros2/sie_ros2:$PWD/ros2/sie_ros2/test${PYTHONPATH:+:$PYTHONPATH}"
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
if [[ "${SIE_JAZZY_SUITE:-recovery}" == step84-maneuvers ]]; then
    export SIE_STEP80_DDS=1 SIE_STEP81_ROUTE="$PWD/state303-route.json"
    cp -- "$SIE_STEP81_ROUTE" "$out/"
    for step in 82 84; do
        mission=sie_exploration.uUWRW5
        [[ "$step" == 82 ]] || mission=sie_exploration.VKT8WG
        mission="$HOME/.local/state/sie/evidence/$mission"
        if [[ -d "$mission" ]]; then
            export "SIE_STEP${step}_EVIDENCE=$mission"
        fi
    done
    dpkg-query -W ros-jazzy-nav2-{smac-planner,planner,controller,regulated-pure-pursuit-controller,behaviors} \
        >> "$out/source-and-environment.txt"
    primitive="$(ros2 pkg prefix --share nav2_smac_planner)/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json"
    printf '%s  %s\n' 105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9 "$primitive" \
        | sha256sum -c --strict | tee "$out/primitive-checksum.txt"
    rc=0
    /usr/bin/python3 -m pytest -q -s ros2/sie_ros2/test/test_step{81_route,82_departure,84_runtime,84_maneuvers}.py \
        2>&1 | tee "$out/test.log" || rc=1

    verify_probe() {
        local name="$1" code=0
        shift
        /usr/bin/python3 -m tools.diagnostics.step80_native_probe "$out/$name" \
            --mock-uart --primitives "$primitive" "$@" > "$out/$name.log" 2>&1 || code=$?
        printf '%s\n' "$code" > "$out/$name-exit.txt"
        if (( code != 0 )); then rc="$code"; fi
        /usr/bin/python3 -m tools.diagnostics.step75_5b_graph_probe \
            > "$out/$name-graph.json" 2> "$out/$name-graph.log" || rc=3
        /usr/bin/python3 -c 'import json, sys; record = json.load(open(sys.argv[1])); sys.exit(record.get("servers_exited_cleanly") is not True or record["lifecycle_error"] is not None)' \
            "$out/$name/shutdown.json" || rc=3
    }

    verify_probe continuation --step81-route "$out/state303-route.json" --step81-spin
    verify_probe boundary --step82-departure --step84-boundary
    (
        cd "$out"
        find . -type f ! -name SHA256SUMS.txt -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS.txt
        sha256sum -c --strict SHA256SUMS.txt
    )
    exit "$rc"
fi
if [[ "${SIE_JAZZY_SUITE:-recovery}" == step86 || "${SIE_JAZZY_SUITE:-recovery}" == step82 || "${SIE_JAZZY_SUITE:-recovery}" == step84 ]]; then
    suite="$SIE_JAZZY_SUITE"
    probe=--step82-departure
    if [[ "$suite" == step84 ]]; then
        probe=--step84-runtime
        export SIE_STEP80_DDS=1
        recorded_mission="$HOME/.local/state/sie/evidence/sie_exploration.VKT8WG"
        if [[ -d "$recorded_mission" ]]; then
            export SIE_STEP84_EVIDENCE="$recorded_mission"
        fi
        /usr/bin/python3 -m pytest -q -s ros2/sie_ros2/test/test_step84_runtime.py 2>&1 | tee "$out/test.log"
    fi
    options=()
    if [[ "$suite" == step86 ]]; then
        probe=--step86
        tests=(ros2/sie_ros2/test/test_step86_frontier.py)
        dpkg-query -W ros-jazzy-nav2-{navfn-planner,planner,controller,regulated-pure-pursuit-controller} \
            >> "$out/source-and-environment.txt"
        /usr/bin/python3 -m pytest -q -rs -s "${tests[@]}" 2>&1 | tee "$out/test.log"
    else
        dpkg-query -W ros-jazzy-nav2-{smac-planner,planner,controller,regulated-pure-pursuit-controller} \
            >> "$out/source-and-environment.txt"
        primitive="$(ros2 pkg prefix --share nav2_smac_planner)/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json"
        printf '%s  %s\n' 105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9 "$primitive" \
            | sha256sum -c --strict | tee "$out/primitive-checksum.txt"
        options=(--primitives "$primitive")
    fi
    rc=0
    /usr/bin/python3 -m tools.diagnostics.step80_native_probe "$out/rpp" \
        --mock-uart "${options[@]}" "$probe" > "$out/rpp.log" 2>&1 || rc=$?
    printf '%s\n' "$rc" > "$out/$suite-native-exit.txt"
    /usr/bin/python3 -m tools.diagnostics.step75_5b_graph_probe \
        > "$out/graph_after_probe_exit.json" 2> "$out/graph_after_probe_exit.log" || rc=3
    /usr/bin/python3 -c 'import json, sys; record = json.load(open(sys.argv[1])); sys.exit(record.get("servers_exited_cleanly") is not True or record["lifecycle_error"] is not None)' \
        "$out/rpp/shutdown.json" || rc=3
    (
        cd "$out"
        find . -type f ! -name SHA256SUMS.txt -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS.txt
        sha256sum -c --strict SHA256SUMS.txt
    )
    exit "$rc"
fi
cmake -S tools/diagnostics/step75_5a_tf_audit -B "$out/build" 2>&1 | tee "$out/configure.log"
cmake --build "$out/build" --target sie_tf_receipts -j2 2>&1 | tee "$out/build.log"
tests=(ros2/sie_ros2/test/{test_step77_jazzy_runtime,test_step77_tf_authority,test_step77_4_motion,test_exploration_mission,test_step78_recovery_policy,test_step76_unified_uart}.py)
if [[ "${SIE_JAZZY_SUITE:-recovery}" == step80 ]]; then
    tests+=(ros2/sie_ros2/test/test_step80_{experience,lattice}.py)
elif [[ "${SIE_JAZZY_SUITE:-recovery}" == step80-integrated ]]; then
    export SIE_STEP80_DDS=1
    /usr/bin/python3 -c 'import inspect, tf2_ros; print(inspect.getsource(tf2_ros.StaticTransformBroadcaster.sendTransform))' > "$out/installed-static-broadcaster.txt"
    dpkg-query -W ros-jazzy-tf2-ros-py >> "$out/source-and-environment.txt"
    tests+=(ros2/sie_ros2/test/test_step80_{experience,lattice,mock_navigation}.py)
elif [[ "${SIE_JAZZY_SUITE:-recovery}" == step81* ]]; then
    export SIE_STEP80_DDS=1 SIE_STEP81_ROUTE="$PWD/state303-route.json"
    tests+=(ros2/sie_ros2/test/test_step81_route.py ros2/sie_ros2/test/test_step80_mock_navigation.py)
fi
/usr/bin/python3 -m pytest -v "${tests[@]}" 2>&1 | tee "$out/test.log"
if [[ "${SIE_JAZZY_SUITE:-recovery}" == step81-spin ]]; then
    # The inventory test needs a fresh process without prior in-process DDS fixtures.
    /usr/bin/python3 -m pytest -v ros2/sie_ros2/test/test_step81_teardown.py 2>&1 | tee "$out/teardown-test.log"
fi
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
if [[ "${SIE_JAZZY_SUITE:-recovery}" == step80-integrated ]]; then
    cp -- recorded-states.json "$out/"
    /usr/bin/python3 -m tools.diagnostics.step80_report "$out" --recorded-only
    : > "$out/profile-status.txt"
    for package in nav2-planner nav2-controller nav2-smac-planner \
        nav2-regulated-pure-pursuit-controller nav2-rotation-shim-controller nav2-mppi-controller; do
        dpkg-query -W "ros-jazzy-$package" >> "$out/nav2-versions.txt" || true
    done
    if share=$(ros2 pkg prefix --share nav2_smac_planner); then
        primitive="$share/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json"
        if printf '%s  %s\n' 105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9 "$primitive" \
                | sha256sum -c --strict | tee "$out/primitive-checksum.txt"; then
            for profile in rpp shim mppi; do
                case "$profile" in
                    rpp) packages=(nav2-planner nav2-controller nav2-smac-planner nav2-regulated-pure-pursuit-controller) ;;
                    shim) packages=(nav2-planner nav2-controller nav2-smac-planner nav2-regulated-pure-pursuit-controller nav2-rotation-shim-controller) ;;
                    mppi) packages=(nav2-planner nav2-controller nav2-smac-planner nav2-mppi-controller) ;;
                esac
                available=1
                for package in "${packages[@]}"; do
                    version=$(dpkg-query -W -f='${Version}' "ros-jazzy-$package" 2>/dev/null || true)
                    if [[ "$version" != 1.3.14-* && "$version" != 1.3.14 ]]; then
                        echo "$profile BLOCKED $package version=${version:-missing}" | tee -a "$out/profile-status.txt"
                        available=0
                    fi
                done
                if [[ "$available" != 1 ]]; then continue; fi
                if /usr/bin/python3 -m tools.diagnostics.step80_native_probe "$out/$profile" \
                    --mock-uart --controller "$profile" --primitives "$primitive" \
                    > "$out/$profile.log" 2>&1; then
                    echo "$profile CAPTURED" | tee -a "$out/profile-status.txt"
                else
                    probe_status=$?
                    result=ERROR
                    if [[ "$probe_status" == 2 && -f "$out/$profile/comparison.json" ]]; then
                        result=INVALID_FIXTURE
                    fi
                    echo "$profile $result see $profile.log and comparison.json" | tee -a "$out/profile-status.txt"
                fi
            done
        else
            echo "BLOCKED pinned lattice primitive checksum" | tee -a "$out/profile-status.txt"
        fi
    else
        echo "BLOCKED State Lattice package unavailable" | tee -a "$out/profile-status.txt"
    fi
    /usr/bin/python3 -m tools.diagnostics.step80_report "$out" --prepare-plans
    for profile in navfn rpp shim mppi; do
        cases="$out/state303-$profile-cases.json"
        [[ -f "$cases" ]] || continue
        options=()
        if [[ "$profile" != navfn ]]; then
            [[ -f "$out/primitive-checksum.txt" && -n "${primitive:-}" ]] || continue
            options+=(--primitives "$primitive")
        fi
        if ! /usr/bin/python3 -m tools.diagnostics.step80_native_probe "$out/state303-$profile" \
                --recorded "$out/state303-map.json" --cases "$cases" "${options[@]}" \
                > "$out/state303-$profile.log" 2>&1; then
            echo "$profile STATE303_PLAN_ERROR" | tee -a "$out/profile-status.txt"
        fi
    done
    /usr/bin/python3 -m tools.diagnostics.step80_report "$out"
fi

if [[ "${SIE_JAZZY_SUITE:-recovery}" == step81* ]]; then
    cp -- state303-route.json "$out/"
    rc=0
    teardown_rc=4
    dpkg-query -W ros-jazzy-nav2-{smac-planner,planner,controller,regulated-pure-pursuit-controller} \
        > "$out/nav2-versions.txt" || rc=1
    extra=()
    if [[ "${SIE_JAZZY_SUITE:-recovery}" == step81-spin ]]; then
        extra+=(--step81-spin)
        dpkg-query -W ros-jazzy-nav2-behaviors >> "$out/nav2-versions.txt" || rc=1
        if ! awk '$2 !~ /^1\.3\.14(-|$)/ { bad=1 } END { exit bad }' "$out/nav2-versions.txt"; then
            echo "Step 81.1 fixture requires Nav2 1.3.14 for the pinned comparison." >> "$out/nav2-versions.txt"
            rc=1
        fi
    fi
    if [[ "$rc" == 0 ]] && share=$(ros2 pkg prefix --share nav2_smac_planner); then
        primitive="$share/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json"
        if printf '%s  %s\n' 105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9 "$primitive" \
                | sha256sum -c --strict | tee "$out/primitive-checksum.txt"; then
            /usr/bin/python3 -m tools.diagnostics.step80_native_probe "$out/rpp" \
                --mock-uart --primitives "$primitive" --step81-route "$out/state303-route.json" "${extra[@]}" \
                > "$out/rpp.log" 2>&1 || rc=$?
            if [[ "${SIE_JAZZY_SUITE:-recovery}" == step81-spin ]]; then
                # The foreground probe has exited. Use a new participant
                # and the unchanged foreign-node inventory.
                if /usr/bin/python3 -m tools.diagnostics.step75_5b_graph_probe \
                    > "$out/graph_after_probe_exit.json" 2> "$out/graph_after_probe_exit.log" \
                    && /usr/bin/python3 -c 'import json, sys; report = json.load(open(sys.argv[1])); sys.exit(report.get("servers_exited_cleanly") is not True or report["lifecycle_error"] is not None)' \
                    "$out/rpp/shutdown.json"; then
                    teardown_rc=0
                fi
            fi
        else
            rc=1
        fi
    else
        rc=1
    fi
    printf '%s\n' "$rc" > "$out/step81-probe-exit.txt"
    printf 'Step 81 probe exit %s. See rpp/comparison.json for maneuver outcomes.\n' "$rc" | tee "$out/profile-status.txt"
    if [[ "${SIE_JAZZY_SUITE:-recovery}" == step81-spin ]]; then
        printf '%s\n' "$teardown_rc" > "$out/step81-teardown-exit.txt"
        printf 'Step 81 teardown exit %s. See graph_after_probe_exit.json and rpp/shutdown.json.\n' \
            "$teardown_rc" | tee -a "$out/profile-status.txt"
    fi
fi

(
    cd "$out"
    if [[ "${SIE_JAZZY_SUITE:-recovery}" == step80* || "${SIE_JAZZY_SUITE:-recovery}" == step81* ]]; then
        find . -path ./build -prune -o -type f ! -name SHA256SUMS.txt -print0 \
            | sort -z | xargs -0 sha256sum > SHA256SUMS.txt
    else
        sha256sum source-and-environment.txt configure.log build.log test.log > SHA256SUMS.txt
    fi
    sha256sum -c --strict SHA256SUMS.txt
)

if [[ "${SIE_JAZZY_SUITE:-recovery}" == step81-spin ]]; then
    if [[ "$rc" != 0 ]]; then
        exit "$rc"
    fi
    exit "$teardown_rc"
fi
