# SIEE — Velocity Smooth working baseline

**CURRENT CONTINUATION — 2026-12-02.** [Nav2 integration handoff](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next: Nav2 integration and autonomous LiDAR/SLAM exploration of the entire accessible apartment, then return RGB/stereo object detection and distance measurement after confident autonomous movement. Historical checkpoints, original failures and qualification limits below remain unchanged. No general navigation or powered-motion admission.

Date: 2026-12-02

## Owner decision

**DECISION — OWNER_APPROVED**

VELOCITY_SMOOTH_WORKING_BASELINE.

The owner accepts the current continuous wheel velocity
controller as the working mobile-platform baseline.

Pronounced jerks disappeared and in-place rotation became
confident, according to the operator's physical observations.

No additional manual-control development or traction tuning
without specific engineering evidence.

## Verified configuration

- Firmware: v4_2_uart_shadow_v16_4_velocity_smooth
- Application bytes: 531568
- Flash usage: 531419 bytes
- RAM usage: 73200 bytes
- Application SHA-256:
  55f4c397d019210bbfe1072203dce34e032e27a00ab7785fb73fc9db2fb73e57
- Host archive SHA-256:
  0bbee7e0eb46ef572dc789e37a6a97264fb660edb6864277a6d45c406ebc6053
- Original implementation base:
  aac50ece31bd6864d5085a8a4fb0f1c8f0daa5c1
- Branch:
  codex/siee-three-sensor-spatial-association-v1-20261126

Continuous velocity interface: CVEL_V1.

Start PWM 210; pivot start PWM 205; ceiling 235.
Running PWM determined by wheel-speed feedback.
ESP32 control period 20 ms.
Encoder acquisition 10 Hz.
Rate Guard and STOP Settle retained.
Existing watchdog, direction and stall protections retained.
Geometry, calibration and reference frames unchanged.

DIRECT PWM remains a separate diagnostic capability,
not a navigation execution interface.

## Final physical evidence

Result: CAPTURE_COMPLETE.

Pi evidence:
`/home/elwis/.local/state/sie/evidence/step76_velocity_smooth.b_c53zt5`

Manifest SHA-256:
`e8705937a86e08c303c0ecbe09299c42d94ec570ceec8a7e51504885955a0547`

Boot session: 536A2869485497E1.
Odometry publications: 3976.
Refusals: none.
Final epoch: 180.
Final controller mode: STOPPED.
UART owners after close: none.

The original evidence retains source_commit=null because
the tested source was not yet committed.

Physical observations and controller status are distinct.
The report retains physical_stop_verified=false and
traction_power_disconnected_operator_attestation=false.
No independent braking-distance qualification is claimed.

All earlier unsuccessful physical trials retain their
original results and evidence.

## Regression verification

Operator-reported results:

- Native controller regression: 12/12 PASS.
- Existing illustrative traction plant: 9/9 PASS.
- Host regression: 65 passed in 1.39 seconds.
- Total executed test cases/groups: 86.

Host tests ran on Ubuntu with ROS 2 Lyrical,
Python 3.14.4 and nav2_msgs installed.

The existing traction plant tests are not a calibrated
physical model of Velocity Smooth.

Publication changes restore the disabled-by-default
powered build selection, motor-off status compatibility
and diagnostic source provenance.

These publication changes passed host regression,
but have not undergone a separate powered physical trial.
The installed tested firmware remains unchanged.

## Recovery

Laptop backup:

`/home/kestabor/SIEE_backups/velocity_smooth_baseline_20261202.Xnqv82`

The backup preserves the exact powered sketch, headers,
native tests, application binary and tested host archive.

Its SHA256SUMS.txt passed verification.

ESP32 upload manifest SHA-256:

`9581b63bdfa34a4cb1a0f6e2299990d6cd22d0b9b742948a0254c0b7fb97efc8`

Do not replace the tested application with an unverified build.

## Established Arduino build procedure

Arduino IDE 2.3.11 AppImage on the operator's laptop:

```bash
~/Applications/arduino-ide_2.3.11_Linux_64bit.AppImage --no-sandbox \
/home/kestabor/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/work/SIE/firmware/esp32/traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity/traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity.ino
```

Board: ESP32 Dev Module.

Use Verify, then Ctrl+Alt+S to export the application.
For an explicitly authorized powered build, select the
existing SIE_STEP76_4_POWERED build flag temporarily.
Do not commit a forced powered default.

Verify actual application SHA-256 and build identity.
Preserve the exact compiled source and application.
Use the established esptool app-only procedure at 0x10000,
not an erase or a bootloader/partition rewrite.

No rebuild or upload is needed merely to restore context.

## Next engineering task

Integrate the existing UnifiedUart with the Nav2
velocity-command and wheel-odometry routes.

Use linear/angular velocity, not fixed PWM or keyboard
arc parameters, as the navigation execution interface.

Review topic ownership, timestamps, TF, fresh command
handling, STOP priority, watchdog and recovery behavior.

Reuse the existing planning, costmap, recorder-only
Controller Server and motor-off qualification results.

Preserve ARCH-014 NO RESTRICTIONS, Data Contracts,
World State authority, Evidence Graph, Task-Sufficient
Accuracy and Hardware Independence.

Mission: autonomous exploration and unified mapping
of the entire accessible apartment.

No artificial mission-duration, distance or room limits.
Frontier selection remains proposed, not frozen.

General navigation_admitted=false.
General powered_motion_authorized=false.
Existing hardware authorization and physical safety
requirements remain applicable.

Open: independent physical-stop qualification,
v13 bounded braking fault, below-LD19-plane obstacle
coverage, live Nav2 actuation and autonomous exploration.

Graphify was not regenerated.
PR #13 is not modified.

Continue without Codex, one checkable step at a time.

## Step 77.6 — continuous low-speed traction review

**FACT.** In `step77_4_nav2.PSXji8` both wheels showed motion in the
first host encoder interval after the command. The first targets were
266/238 ticks/s and the first detected increments were +2/+1. The
approved manual baseline used 253/251 ticks/s for straight movement.
Later in the Nav2 approach, targets were still 99/134 ticks/s when
both encoder increments fell to zero. A following status showed
applied PWM 210/210, then odometry speed reached 0.197 m/s.
The old journal does not distinguish a fresh launch after COAST
from RUNNING recovery. The acoustic cause and sustained per-wheel
effort below this range are unqualified.

**DECISION — instrument the original controller.** The trace-only
build uses `SIE_STEP77_6_TRACTION_TRACE=1`. The control output and
all protection logic remain those of Velocity Smooth. A preallocated
384-record rolling buffer is written after the existing GPIO output
step, with the existing controller lock already held. It records
every 20 ms while either wheel is starting or recovering, on
traction, recovery, applied-mode or synchronization transitions, and
at 100 ms cadence during ordinary running. The write path does no
I/O, allocation, formatting or extra locking. STOP applies the
existing outputs before its trace record. Buffer overwrite loses
old observations and does not change control. The trace timestamp is
taken after both output updates. It does not measure electrical torque
or separately timestamp the two GPIO writes.

After the owner releases the UART and the controller reports STOPPED
or FAULT, the read-only `CTRACE_V1` request copies at most one record
under the existing mutex and formats the reply after releasing it.
Recording adds no live traffic. The reply returns boot ID, oldest
cursor, next cursor, effective cursor and the record. The reader
detects a changed snapshot or boot and preserves raw exchanges and a
SHA-256 manifest. Each wheel array is
`[traction, recovering, launch_ticks, filtered_valid, filtered_mps, target_ticks_s, pin_mode, applied_pwm]`.
Traction codes are IDLE=0, STARTING=1, RUNNING=2, COASTING=3.
Pin modes are COAST=0, BRAKE=1, DRIVE=2. Controller mode codes follow
the existing enum (LEGACY, BRAKING, COAST_SETTLING, STOPPED, ARMED,
FAULT). Encoder measurement time and output observation time use
separate ESP32 monotonic microsecond fields. Synchronization status
reports the enabled path-error correction and the trace carries the
signed path error.

For integrated extraction, upload, rollback and the two-goal retention assessment, see the [Step 77.6 deployment runbook](../diagnostics/esp32_traction_trace_deployment_step77_6.md).

Use the read-only tool only after a separately authorized run has
ended and released the UART, without resetting the controller.

```bash
PYTHONPATH="$PWD:$PWD/ros2/sie_ros2" /usr/bin/python3 -m tools.diagnostics.step76.read_traction_trace
```

**HYPOTHESIS — next traction correction for review.** Preserve the
validated breakaway effort and independent per-wheel progress check.
For startup balance, compare measured progress against each wheel's
commanded signed travel and limit the leading side's extra effort
when the other wheel lags. Do not lock wheel rates together during
a turn or delay STOP while waiting for either wheel. During running,
keep an estimate of rolling effort separate from the breakaway ramp.
Use encoder-window feedback to adapt that effort progressively and
respect the overspeed ceiling; first determine whether the approach
failure is effort falling below loaded sustain or incorrect recovery.
On return from COAST while still rolling, resume from learned rolling
effort with a bounded change. Use breakaway only after evidence of
lost progress, within the existing stall budget. On target changes,
blend rolling effort rather than immediately scaling it by the new
target ratio, while preserving zero, reversal and watchdog behavior.
No minimum stable speed is established by PSXji8 or by the native
plant. These changes are proposals, and the trace candidate does not
apply them.

**Verification scope.** Native tests compare outputs with and without
trace capture during unequal startup, synchronization, overspeed
COAST, restart and STOP. They also check overwrite and UART-reader
refusal. Compilation and native execution cannot measure hardware
scheduler jitter. The accepted binary is kept independently and no
ESP32 flash or physical run is part of this preparation.
