# Step 76.3 — Unified UART motion and odometry

**DECISION — motor-off diagnostic.** Step 76.2 qualified the deployed
v16 application under traction power disconnection. Step 76.3 uses the
same image with continuous drive PWM inhibited. Physical braking
remains unqualified, and the v13 braking defect remains open.
[Step 76.2 evidence and source verification](esp32_v16_motor_off_step76_2.md#step-762-closure)

## Shared owner and timing

The opt-in Pi runner holds the existing UART lease and the odom TF
authority lease. One owner serializes all UART frames for v16 STATUS,
CSTATUS, arm, target, STOP and unmodified WHEEL_ENCODERS_V1. CRC,
request IDs, the Pi device checks and the 250 ms UART timeout use the
existing infrastructure. Live encoder replies reach the existing
continuity validator, differential-drive integrator, covariance
configuration, ROS receipt clock and odometry/TF serializers. The runner
publishes the matching `/odom` and `odom → base_link` TF pair on a local
Jazzy graph, checks that both publishers belong to the runner, and closes
the UART and its publishers on exit.

The execution adapter supplies the existing stamped velocity freshness
and differential-drive conversion. The owner accepts one latest pending
target; it sends a source command at most once and increments the
sequence on accepted targets. STOP and terminal zero clear pending work.
STOP takes the next slot after a transaction already selected or in
flight. A blocked UART exchange may take the full UART timeout. The
ESP32 watchdog covers silence independently. Telemetry due at the
configured 10 Hz takes precedence over ordinary unsent targets. The
runner also checks active v16 state against the boot, epoch, sequence,
lease and last accepted targets. No automatic rearm or reconnection
occurs after communications or validation failure. Cleanup attempts
STOP only and records ambiguity if an acknowledgement and Brake
status are unavailable.

Device-time brackets use the device timestamp and host monotonic
request/receipt interval from encoder and continuous status samples.
CSTATUS timestamps have millisecond resolution. The diagnostic applies a
2 ms bound on additional clock-rate uncertainty within a 350 ms anchor
lifetime. Disjoint consecutive brackets, stale evidence and insufficient
time to transmit are refused. Conservative conversion caps the
requested deadline both at the source-command expiry and below the
firmware's 250 ms future horizon. Wire acknowledgements and Brake
readback are device behavior evidence. Neither measures physical stop
latency.

## Review of Nav2 wheel signs and limits

**FACT — archived Jazzy Controller Server output.** All 18 files in the
local Step 75.6e synthetic copy passed its manifest
`bd7028091d1c2f31d1e3d38a5c5543cd364745d82c6c50df2ecfecc64edfb3d5`.
The original copied `controller_velocity.jsonl` SHA-256 is
`e9e302983cc35d5ef00f53d39d15d3651a5dcc60d24099d41f05fcb7af67592a`.
The recorded four-case stream includes 82 commands with both wheel
targets positive and five terminal zeros. No recorded command crossed a
wheel direction within a case. Five of the goal-case targets exceeded
v16's ±300 ticks/s limit; the right-wheel peak was 350.174 ticks/s
from the qualified wheel geometry. These checks used the actual
recorded `linear.x` and `angular.z` values before quantization.
The new owner refuses those targets and requests STOP without changing
wheel geometry or clipping curvature.

**FACT — configuration and calculated behavior.** The current
Regulated Pure Pursuit configuration disables body-path reversing and
enables rotate-to-heading with a 0.4 rad/s request. A pure rotation
at that rate calls for about +58.6 and −58.3 ticks/s in the two wheels.
Transitioning between forward motion and rotate-to-heading can
reverse one wheel. For v16 a zero target for one wheel does not erase
that wheel's direction within the arm epoch. The owner stops before
transmitting a sign reversal and requires a separate explicit
rearm after verified settling. The earlier capture provides no
physical transition evidence. Safe handling of direction changes
and commands above the cap remains an integration requirement
before admitting unrestricted Nav2 tracking.

## Pi procedure

Use the deployed v16. Keep traction motor power physically disconnected,
both wheels stationary and other Pi UART clients stopped. Run from the
published Step 76.3 checkout on the laptop. The launcher assumes the
existing Pi Jazzy installation and interactive SSH. It sends a
hash-verified archive of the tracked source, then runs the qualification
in local ROS domain 199. The command starts no live Nav2, LiDAR or
camera process. It requires no upload or reset.

```bash
(
  set -euo pipefail
  cd "$HOME/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/work/SIE"
  commit=$(git rev-parse HEAD)
  archive=$(mktemp /tmp/sie-step76-3.XXXXXX.tar.gz)
  git archive --format=tar.gz --output="$archive" "$commit" -- \
    tools/diagnostics/step76/{execution,fixture,motor_off_v16,unified_uart,qualify_unified}.py \
    ros2/sie_ros2/config/wheel_odometry_v1.yaml \
    ros2/sie_ros2/sie_ros2/{wheel_odometry,wheel_odometry_node,wheel_odometry_uart}.py \
    firmware/esp32/tools/wheel_encoder_telemetry_v1.py \
    vision_core/tools/uart_http_transport.py
  digest=$(sha256sum "$archive")
  digest=${digest%% *}
  stage=$(ssh elwis@100.70.100.29 \
    'umask 077; root="$HOME/.local/state/sie/deployments"; mkdir -p "$root" && mktemp -d "$root/step76_3_v16.XXXXXX"')
  [[ "$stage" =~ ^/home/elwis/\.local/state/sie/deployments/step76_3_v16\.[[:alnum:]]{6}$ ]]
  scp -- "$archive" "elwis@100.70.100.29:$stage/runner.tar.gz"
  ssh -t elwis@100.70.100.29 "set -e; cd '$stage';
    echo '$digest  runner.tar.gz' | sha256sum -c --strict;
    tar -xzf runner.tar.gz;
    . /opt/ros/jazzy/setup.bash;
    unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_LOCALHOST_ONLY;
    export ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;
    export SIE_STEP76_SOURCE_COMMIT='$commit' SIE_STEP76_ARCHIVE_SHA256='$digest';
    PYTHONPATH=\$PWD/ros2/sie_ros2:\$PWD python3 -m tools.diagnostics.step76.qualify_unified --traction-power-disconnected"
)
```

The fixture starts with an encoder baseline, explicitly arms, and sends
small synthetic forward/steering requests for five seconds at a 15 Hz
offer rate. The tiny targets keep the requested PWM below the normal
stall guard while the output is inhibited and the wheels are stationary.
It challenges the resulting positive wheel directions with a Nav2-shaped
rotate request and verifies STOP before transmission. After verified
settling and explicit rearm it sends small opposite-signed rotation
targets for two seconds. It queues a target and verifies that STOP wins
the next slot. The final state is STOPPED with the drive gate inhibited.
Host timing, actual command and telemetry rates, UART attempts, ESP32
sample times, epoch checks and odometry publications are recorded. The
fixture obtains the current boot ID automatically and never accepts a
boot transition within a run. UART timeout/loss and stale input
regressions are exercised with offline simulation.

**FACT — offline serial-airtime model.** At modeled 115200 baud the
forward/steering phase accepted 73 commands and 49 encoder samples,
with 14.55 command acknowledgements/s and 9.79 encoder samples/s.
Median request-to-acknowledgement was 8.25 ms and median telemetry
turnaround was 34.29 ms. The rotation phase accepted 30 commands and
20 samples. The model omits Pi scheduling and actual device
processing time. Target timing remains for the operator run.

Evidence is under `~/.local/state/sie/evidence/step76_3_unified_uart.*`.
Verify the printed directory and manifest digest from the laptop.

```bash
ssh -t elwis@100.70.100.29 \
  'cd "$HOME/.local/state/sie/evidence/REPLACE_WITH_PRINTED_DIRECTORY_NAME" &&
   sha256sum -c --strict SHA256SUMS.txt && sha256sum SHA256SUMS.txt'
```

**OPEN.** Pi concurrency timing and physical braking remain unverified
until operator evidence is returned. The test does not enable Nav2
motion execution. `navigation_admitted=false` and
`powered_motion_authorized=false`.
