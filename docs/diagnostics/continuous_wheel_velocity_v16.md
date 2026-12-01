# Step 76.1 — ESP32 continuous wheel velocity candidate v16

**DECISION — motor-off candidate, 2026-12-01.** The v16 sketch is
separate from deployed v15 and retains the v15 bounded operation and
`WHEEL_ENCODERS_V1` schema. The periodic control task reads the same
cumulative encoder totals without consuming UART sample sequence IDs.
The published binary inhibits continuous drive PWM at the motor output
writer. It runs the complete controller, keeps calculated signed PWM
requests visible, and can request Brake and Coast for a motor-off pin
check. Legacy bounded operations retain their existing restrictions.
Keep traction power physically disconnected throughout qualification.
`navigation_admitted=false` and `powered_motion_authorized=false`.

## Control, ownership and replay protection

The ESP32 samples signed wheel encoder ticks on its own 20 ms FreeRTOS
schedule. The independent per-wheel controllers use signed targets in
ticks/s and measured tick deltas over actual ESP32 elapsed time. The
draft PI gains, ±300 ticks/s target cap, and 160/255 PWM cap are motor-off
candidate values. They are unqualified for trajectory tracking. Wheel
geometry does not enter the device controller. Encoder faults, long
sample gaps, invalid deltas, unsafe rates, wrong-direction progress and
stall disarm the continuous controller and request Brake. A zero target
requests Brake on that wheel. A sign reversal within an arm session
requires STOP and a fresh arm after settling.

One command transfers exclusive control from the idle legacy state to
continuous mode. It is refused while legacy work or guard activity is
pending, and it cannot clear a fault. Once claimed, legacy mutation
requests are refused and the legacy update loop and guard task do not
write outputs. Continuous ownership persists until an authorized reboot.
All STOP and control output writes serialize against each other. The
20 ms task expires motion without ROS or UART processing. After a stop,
the device requests Brake for at least 400 ms and waits for consecutive
quiet encoder samples, then checks the samples again in Coast. A failure
to settle or resumption of motion after Brake release latches a
continuous fault. Quiet encoder counts and commanded pin states are
diagnostic observations.

The existing UART2 framing is unchanged. The request starts with
`@1|request-id|`, ends with `|CRC16` and a newline, and uses the
existing CRC and distinct 8-hex request IDs. Fields after the prefix are:

| Operation fields | Meaning |
| --- | --- |
| `CSTATUS_V1` | Read continuous ownership, epoch, device time, targets, observed rates, drive gate and commanded pin states. |
| `CENTRY_V1|boot|epoch|deadline_ms` | Claim the idle controller and enter Brake and settle. Does not arm. |
| `CARM_V1|boot|epoch|deadline_ms` | Explicitly arm after the stopped state and fresh encoder feedback. Returns accepted with zero targets and advances the epoch. |
| `CVEL_V1|boot|epoch|deadline_ms|sequence|right_ticks_s|left_ticks_s` | Replace both independent signed targets on a newer sequence within the current arm. |
| `STOP` | Invalidate outstanding grants, discard targets and request Brake immediately when continuous owns the motors. Legacy STOP is otherwise retained. |

`deadline_ms` is an absolute **64-bit ESP32 monotonic millisecond**
value. CSTATUS returns device time and deadline as decimal strings.
Each entry, rearm or target must carry a future deadline at most 250 ms
away on the device clock. A later receipt cannot renew an expired
request. The MCU rejects wrong boots, consumed epochs, duplicate or
out-of-order sequences and expired leases. STOP and lease expiry
invalidate outstanding commands. A fresh explicit rearm is required
after expiry. A continuous fault cannot be rearmed. The default v16
binary's physical drive inhibition cannot be changed through UART.
Acceptance and STOP replies do not verify physical rest.

## One UART owner

**PROPOSAL — host design.** Use the existing resolved-device checks,
`v7_operator_one_step.lock`, exclusive descriptor and CRC framing.
Replace the separate odometry opener in continuous mode with one broker
holding that lease and sharing decoded `WHEEL_ENCODERS_V1` samples
with the existing continuity validator and odometry integration.
In the original Step 76.1 checkpoint the read-only adapter pinned v15.
A continuous UART owner must explicitly validate its v16 build and
pin its boot ID. The owner
serializes at most one outstanding transaction and keeps only the
latest pending wheel target. It drops unsent targets when STOP is
requested and prioritizes STOP over telemetry and regular writes.
The current v15 telemetry timeout of 250 ms is not a STOP bound.
The ESP32 expiry path remains independent when the host is blocked or
the link is absent. Any recovery must obtain a fresh device state and
requires separate authorization before rearm. No Pi motor transport
or ROS command route is added here.

## TA6586 review and braking limit

**FACT — repository wiring and IC datasheet.** The inherited pin
assignments are right reverse GPIO25 and forward GPIO33, left reverse
GPIO27 and forward GPIO14. These are ESP32 GPIO numbers. GPIO26
remains unused. Both-low inputs are documented as open bridge
outputs, and both-high inputs command both outputs low. This agrees
with v15 software Coast (`0/0` on each input pair) and Brake
(`255/255` on each pair). The operator previously identified the
6 V TA6586 drive and GB37-520 motors. The actual input levels at
the installed IC, connector-to-pin continuity, switching timing
and braking response remain unmeasured by this review. Readback on
the GPIO or completion of `analogWrite()` is software evidence.
[TA6586 manufacturer datasheet](https://d148k72crfmm2d.cloudfront.net/wp-content/uploads/2021/12/1809091025_RZ-Wuxi-Smart-Microelectronics-TA6586_C128851.pdf)

**FACT — v13 remains open.** In the original evidence the brake
request was at R/L 15/13, software output calls completed after
38 µs, and counts ended at R/L 27/25 against hard limits 22/22.
Neither v15 telemetry qualification nor the v16 motor-off candidate
verifies the electrical or physical stopping behavior. Carry forward
the original fault and its guard envelope.
[v13 physical evidence](siee_esp32_brake_v11_v13_20261123.md)

## Software build and next operator action

Build with Arduino CLI 1.6.0 from Arduino IDE 2.3.11, Espressif
Arduino core 3.3.12, ESP32 Dev Module `esp32:esp32:esp32` and the same
default board options as v15. The target artifact is the application
`.ino.bin`. Confirm its digest before reviewing a later deployment.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 --build-path /tmp/sie-v16-review \
  firmware/esp32/traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity
```

**FACT — offline build and tests.** The application uses 524,455 bytes
of program storage and 72,712 bytes of global memory. The targeted
suite passed 72 tests and 17 subtests, including native C++ execution
and framed UART requests against the sketch's dispatch code.

**Application SHA-256** — `96442275632077d9e8271d87e8769372979bb2c8fb8cec77c7c0fcc76a6c9498`.

The next operator action is independent review of the source,
application digest and motor-off test plan. Any upload requires
separate authorization. After an authorized upload with traction
power disconnected and existing UART clients stopped:

1. Acquire the existing exclusive UART lease and read STATUS,
   CSTATUS and two or more `WHEEL_ENCODERS_V1` samples. Confirm v16
   identity, the current boot, LEGACY state, zero PWM, no faults,
   encoder sequence continuity and the disabled continuous drive gate.
2. Enter continuous ownership with a fresh device deadline. Watch
   Brake, Coast settling and STOPPED. Verify that legacy MOVE and
   STEER are refused in this mode. Explicitly arm, apply small signed
   targets to the controller model, and verify independent requested
   rates and no applied drive PWM. Use slow manual wheel movement
   only if separately approved and needed to confirm feedback signs.
3. Check stale deadline, old boot and old sequence rejection. Send
   STOP while targets are nonzero and verify targets clear, the epoch
   changes, and no old target resumes. In a separate arm, withhold
   refresh and verify the device-side watchdog through recovered
   read-only CSTATUS. Observe Brake and Coast at actual driver
   inputs if instrumentation is available. If absent, label that
   evidence as commanded GPIO state.
4. Save framed requests, replies and monotonic timestamps, the
   reported pin states, encoder evidence, firmware digest and
   shutdown lease verification. Stop without rearm and release
   the sole port owner. Physical braking and powered exploration
   remain separate authorization and validation steps.

The mobile MVP remains autonomous exploration and unified mapping of all
accessible rooms. Keep below-plane obstacle coverage as an open powered
exploration condition. [Earlier motion and braking plan](continuous_motion_step76.md)

## Step 76.2 operator procedure

The operator completed source review and verified the application hash.
The separate [Step 76.2 runbook](esp32_v16_motor_off_step76_2.md) records
the app-only upload procedure and the automated Pi qualification.

## v16.1 disarmed relocation correction

Use the revised candidate for Step 76.3. The original Step 76.2 binary,
source checkpoint, evidence and recovery option remain available.
v16.1 tracks wheel motion while disarmed and gates arming on fresh quiet
feedback. Powered-stop observation begins only after an applied DRIVE
request. The corrected image retains continuous drive PWM inhibition.
[Audit, image digest and operator launcher](unified_uart_step76_3.md#disarmed-relocation-correction-and-restriction-audit)
