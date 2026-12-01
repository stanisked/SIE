# Step 76.4 — Supervised physical continuous motion

**DECISION — scope, 2026-12-01.** Step 76.3 qualified communication and
odometry with v16.1 in the motor-off configuration. Its achieved rates are
sufficient for the MVP. Step 76.4 prepares one supervised physical
session. Autonomous navigation and general powered motion remain
unadmitted. No physical verdict exists until the operator supplies
independent stopping evidence.
[Step 76.3 closure](unified_uart_step76_3.md#step-763-closure)

## Implementation and ARCH-014 review

The supervised firmware variant uses the existing local 20 ms independent
wheel PI, cumulative encoders, STOP, brake observation, signed-rate and
stall protection, exclusive UART lease and 250 ms device watchdog. Only
the explicitly selected build enables continuous drive PWM. The default
build and the original v16.1 binary remain motor-off. Geometry, PI gains,
the existing 160 PWM cap and the ±300 ticks/s firmware envelope are
unchanged. A refusal to move or a stall is hardware evidence for review.
Existing v13 output or encoder guards are kept intact.

The compiled variant identifies itself as
`v4_2_uart_shadow_v16_2_supervised_continuous`. The build used
524,679 bytes of program storage and 72,712 bytes of global memory.
Offline verification passed 122 tests and 17 subtests, with one ROS
test skipped because `rclpy` was unavailable locally. The moving
encoder fixture exercises software behavior only.

The unified owner uses a common scale factor for both wheel rates when
either would exceed ±300 ticks/s. It scales before integer rounding and
records the factor. This keeps the requested curvature within encoder
quantization, including the previously observed Nav2 request that
demanded 350.174 ticks/s from the right wheel. There is no independent
per-wheel clipping, speed optimization, path-length cap, or new
navigation restriction.

For a requested sign reversal, the powered owner first issues STOP.
It sends no reversed target before fresh quiet odometry, firmware
disarmed Coast and a verified arm-ready state. It then uses a new
firmware epoch and the latest command **issued after** that state was
observed. The fresh source stream must continue during the planned stop.
Terminal zero, operator STOP, source loss, a boot or epoch failure,
or transport failure cancel the pending reversal. No stale command is
replayed or automatically resumed. This is a safe time-domain change in
execution for an active request. Both wheel signs remain available.

ARCH-014 was applied to the firmware build, host owner, launcher and
test. The current hardware envelope, independent cutoff, supervisor
authorization, and fresh feedback on a sign transition are functional
safety provisions. The short scripted command windows delimit this trial
only. They impose no mission distance, route shape or room limit. The
test uses an isolated producer and live odometry. It creates no live
Nav2 velocity route and publishes no navigation admission.

## v13 braking evidence

The original raised-wheel RIGHT 8° run requested Brake at R/L 15/13.
Software issued the output writes 38 µs later. Final counts were R/L
27/25 against hard limits 22/22, with a latched
`BOUNDED_DISTANCE_LIMIT / ENCODER_LIMIT_REACHED`. The output call timing
does not measure driver pin levels, motor current or physical braking.
The original laptop backup remained intact and was rehashed.
[v13 diagnosis and provenance](siee_esp32_brake_v11_v13_20261123.md)

- Backup: `/home/kestabor/SIEE_backups/v13_right8_20261123/v13_fault_evidence.tar.gz`.
- SHA-256: `fb3f661f38cc5e0001635507d9e18e5cb3d6db8478c658df4b0f897a6f4c37cd`.

Step 76.4 observes loaded-floor continuous stopping. Its result cannot
retrospectively close or relabel the bounded v13 fault. The known
below-LD19-plane obstacle limitation remains relevant to future
navigation. This test uses a physically clear area and direct supervision.

## Operator procedure

1. Obtain explicit authorization for the **manual upload and supervised
   physical trial**. Keep traction power disconnected during upload and
   startup. Preserve the verified v16.1 image for recovery. Use the
   existing [app-only upload block](esp32_v16_motor_off_step76_2.md#1-operator-upload-after-separate-authorization)
   with these exact assignments for v16.2. The board remains
   `esp32:esp32:esp32`, Arduino CLI 1.6.0 and Espressif Arduino core
   3.3.12. The build selection was
   `--build-property 'compiler.cpp.extra_flags=-DSIE_STEP76_4_POWERED=1'`.

   ```bash
   bin="$HOME/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/outputs/step76_4/$bin_name"
   expected=825814bdb563b83c2791cba59714c866741e4528fe8b214158506287c5a4c81d
   ```

2. Use a clear, level area with room to stop clear of people and objects.
   Keep the physical traction cutoff immediately reachable. Put a visible
   mark on the cart or wheel and a stationary reference on the floor.
   Use an independent view of motion and rest, preferably phone video
   covering the marker, floor and terminal event cues. Verify the cutoff
   is at hand before connecting traction. Stop other Pi UART clients.
   From the published checkout on the laptop, run:

   ```bash
   bash tools/diagnostics/step76/launch-unified-from-laptop.sh --supervised-powered-test
   ```

3. After the disarmed preflight, connect traction only for the supervised
   test and press Enter when clear. Observe forward motion, steering and
   the wheel reversal through a stop, followed by explicit STOP. At the
   second prompt, verify the cart is at rest and the area is clear, then
   press Enter for the watchdog case. The runner stops sending target
   updates and continues read-only observations. If behavior is unexpected,
   use the physical cutoff immediately and cancel with Ctrl+C. When the
   capture ends, disconnect traction and keep the raw evidence.

## Review and acceptance

The runner records accepted wheel targets, measured encoder rates, live
odometry, signed applied PWM status, epoch transitions, explicit STOP and
watchdog Brake, with UART and device timestamps. Its successful result is
`CAPTURE_COMPLETE` with `physical_stop_verified=false`. Hardware
acceptance requires independent observation of forward motion, steering
and the reversal pause, followed by actual rest in both stop cases
without unintended restart. Report observed elapsed time and travel where
the recording supports them, what features show physical rest, and
measurement uncertainty. A firmware state or encoder status alone cannot
verify chassis stopping. Preserve all failures and footage or observation
notes under the run identity. No numerical stopping accuracy threshold is
introduced by this procedure.

Verify the three journal/report files using the printed evidence location
and compare the manifest digest with the runner's output.

```bash
ssh -t elwis@100.70.100.29 \
  'cd "$HOME/.local/state/sie/evidence/REPLACE_WITH_PRINTED_DIRECTORY_NAME" &&
   sha256sum -c --strict SHA256SUMS.txt && sha256sum SHA256SUMS.txt'
```

`navigation_admitted=false`, `powered_motion_authorized=false` for the
general system. The supervised test requires the separate authorization
above. The v13 braking defect remains open.
