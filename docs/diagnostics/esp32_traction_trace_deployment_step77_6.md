# Step 77.6 ESP32 traction trace deployment

**FACT.** The trace application was built from
`200c77b1a14bc5d90c7c86f889f7e3f46865c77a` with Arduino ESP32 Core
3.3.12, board `esp32:esp32:esp32`, and
`compiler.cpp.extra_flags=-DSIE_STEP76_4_POWERED=1 -DSIE_STEP77_6_TRACTION_TRACE=1`.
The saved build image and packaged application have the same digest.
Esptool 5.3.1 validated the ESP32 image header and footer. The header uses
DIO, 80 MHz and 4 MB. The source retains the ESP-WROOM-32/ZK-5AD and
quadrature encoder wiring, including the GPIO33 substitution. These are
source and artifact checks. Check the actual programming device on the
laptop immediately before writing.

## Upload and recovery

Physically disconnect traction power before either upload. Use the existing
ESP32 programming adapter on the laptop, with the serial monitor and any
competing application closed. The upload script checks the exact image hash,
ESP32 image format and programming-device ownership. It writes the application
slot at `0x10000`, preserves flash settings and saves checksummed upload logs.

```bash
bash tools/diagnostics/step76/upload-traction-trace.sh candidate \
  "$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/step77_6_trace_artifact/sie_step77_6_traction_trace.ino.bin"
```

The accepted Velocity Smooth application remains available in the verified
backup. To restore it, with traction power disconnected, use the same
application-only recipe with the rollback image.

```bash
bash tools/diagnostics/step76/upload-traction-trace.sh rollback \
  "$HOME/SIEE_backups/velocity_smooth_baseline_20261202.Xnqv82/firmware/traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity.ino.bin"
```

## Navigation session and evidence

Stage from the laptop. Run the exact command printed by the launcher in the
existing Pi ROS Jazzy shell using the established discovery environment.
Physical movement is a separate supervised operator action.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh nav2-traction-trace
```

Finish through the existing `CANCEL` path. Once STOP is verified and the
original UART lease is released, the collector takes a fresh exclusive lease
and sends only read-only `CTRACE_V1` requests. Firmware serves the trace only
in STOPPED or FAULT. The collector checks the session boot and frozen cursor
bounds, releases UART, and stores `traction_trace.jsonl` and
`traction_trace_uart_attempts.jsonl` in the session manifest. Readout status
is in `qualification.json` under `traction_trace`. An empty or overwritten
trace is INCOMPLETE. A failed or skipped read leaves the motion result intact.

```bash
sha256sum -c --strict SHA256SUMS.txt
```

## Retention assessment

**FACT.** The ring retains the last 384 records. The fastest periodic
cadence is 20 ms while either wheel starts or recovers, equivalent to
about 7.68 seconds at that cadence before accounting for immediate STOP
or other mode changes. Ordinary running is sampled every 100 ms.

The checksum-verified PSXji8 UART journal showed six armed spans
from CARM ACK to STOP dispatch, totaling 13.726 s across the two goals.
Sampling each at 100 ms would take about 140 records before STOP and mode
changes. At 20 ms those spans alone budget about 689 records. PSXji8 has
no trace of per-tick wheel states, so it cannot establish where the
actual record count would fall in that range.

**OPEN.** The reviewed image can collect a trace for two successive goals,
but retention of the first launch is unverified. When that launch is the
priority, finish the session after the first goal and extract before the
next session. This is an evidence collection option. There is no cap on
goals or runtime in the launcher. If one uninterrupted two-goal trace with
guaranteed retention is required, review larger diagnostic-only storage
or first-launch preservation in a separate candidate.
