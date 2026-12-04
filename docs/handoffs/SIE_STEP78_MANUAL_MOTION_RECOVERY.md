# Step 78 Phase A — Manual motion recovery

**Current status: physically accepted for supervised manual DIRECT PWM recovery.** See the physical review below. Phase B is operationally integrated and software verified; its Jazzy and physical acceptance remain open. [Current Phase B handoff](SIE_STEP78_AUTONOMOUS_MOTION_RECOVERY.md).

**Historical software candidate.** Source `06a1229b639ac1da686243a189c9c9ec50e2deec`.
Baseline `19ca48288efef1398a6641d7b4f063ac026cb33b`. Keep the original autonomous
failure packages and v13 braking fault. Physical validation was open at candidate preparation.

## Fault lifecycle

Previously the loaded/direct startup and running progress protections called
`beginStop(..., true)`, which applied BRAKE and left the continuous
controller in FAULT. Encoder telemetry exposed the latch and UnifiedUart's
odometry validation terminated the session. STOP could not clear that latch.

The keyboard negotiates `manual_recovery_v1` from CSTATUS and opts in on
CARM. For this loaded manual path, `BREAKAWAY_NOT_FOUND` and
`WHEEL_PROGRESS_MISSING` invalidate the command epoch and run the existing
BRAKE and powered settle sequence. CSTATUS retains the reason, event epoch,
device time, wheel identity, last effort and speed/progress snapshot during
the blocked stop, including an intervening operator STOP. The UART journal
records the event and the subsequent confirmed settle. CTRACE remains available
for read-only extraction after UART release. Its finite ring can overwrite
earlier records, so capture it promptly after exiting the session.

UnifiedUart reconciles only this known event at the expected boot and epoch.
It clears the mailbox, reversal state and cached feedback. A new keyboard
maneuver requires STOPPED with zero effort and COAST on both wheels, current
controller arm readiness, valid stationary encoder feedback and an explicit
new arm. The operator releases the direction key and presses Space to
acknowledge the stopped event, then chooses a new direction. This separates
a deliberate request from key repeats. No automatic replay or retry
counter exists. A repeated blockage still stops under the same protections.
Encoder timing/sample integrity, wrong direction, overspeed, interlocks,
failed stop/settle, watchdog and UART authority checks keep their existing
behavior. Insufficient encoder progress alone cannot determine whether
the cause is an obstacle, floor resistance, a disconnected motor or a
mechanical defect. If the behavior persists after an independently checked
change in conditions, stop the experiment and inspect the hardware.

The capability is opt-in. Existing keyboard clients can use an older image
without recovery, and autonomy keeps its previous firmware fault behavior.
No change to the traction profile, calibration, reversal handling or
Data Contracts. Software does not establish physical braking or cutoff
effectiveness.

## Verification and packages

24/24 native tests passed with BPuxDN and dTHePf replay enabled.
129/129 host regressions passed, including block detection through encoder
read, target refusal, status and STOP interleaving, alternative signed
commands, rejection of stale requests, unknown epoch, critical latch, UART
disconnect and keyboard buffering. The ESP32 build passed with Arduino CLI
1.6.0 and ESP32 Core 3.3.12 using FQBN `esp32:esp32:esp32` and
`SIE_STEP76_4_POWERED=1`, `SIE_STEP77_6_TRACTION_TRACE=1`. Build inputs
were compared byte for byte with the executable commit.

Laptop package
`$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/step78_manual_recovery_06a1229`.
Manifest SHA-256 `8f0406c24ed3a4e130738c2bd827bd8a10a24e3be9ff84744b20364ae43dec42`.
Application SHA-256 `e313ee020e1cabd8502e94b1fde5415e23b7b1bbd6dcfc622e8ea0e1f8a80d4d`.

## Operator procedure after separate authorization

1. Preserve the currently deployed image and its digest. Verify the package
   manifest. With traction physically disconnected, upload the candidate
   with the existing app-only programming procedure. The ESP32 programming
   USB device must be free.
2. Stage the archive on Pi and verify it before extraction. Run the keyboard
   session in an interactive Jazzy shell using the commands below. The
   Arduino programming device and ESP32 UART have separate owners. Stop any
   simultaneous odometry/navigation owner first.
3. Keep independent traction cutoff within reach and use a supervised clear
   area. Connect traction only after the manual preflight and operator
   authorization. Verify normal drive and STOP first. Arrange a controlled
   supervised case of inadequate wheel progress without hands near the
   drivetrain or an immovable collision target. Verify BRAKE, settling and
   the blocked event with no resumed drive from a held direction key.
   Release the key and press Space, then issue a different maneuver only
   along a visibly unobstructed direction. If braking or controller health
   cannot be confirmed, use the cutoff and end the trial. A repeat event
   should stop again without an automatic retry.
4. Exit with Q, disconnect traction and verify device release. On the same
   boot, use the read-only trace command below before further trials. Verify
   both evidence manifests and correlate event epoch/time, blocked wheel,
   measured rates, applied modes, new arm and actual movement. Keep the
   physical cutoff result separate from the software STOP evidence.

Upload after separate approval and physical traction disconnect:

```bash
pkg="$HOME/Documents/Codex/2026-11-26/implement-siee-live-temporal-association-shadow-2/step78_manual_recovery_06a1229"
(cd "$pkg" && sha256sum -c --strict SHA256SUMS.txt) &&
  bash "$pkg/upload.sh" step78-manual-recovery "$pkg/application.bin"
```

Transfer the reviewed runtime archive, then in the Pi shell:

```bash
# Laptop
scp "$pkg/keyboard-runtime.tar.gz" elwis@piecake.local:~/
```

```bash
# Pi
printf '%s  %s\n' 5319472e68a93fdc4f7e8118a2f00f091fc91e0c9e80a7472cbf732587dd53bf \
  "$HOME/keyboard-runtime.tar.gz" | sha256sum -c --strict &&
  stage=$(mktemp -d "$HOME/step78-manual.XXXXXX") &&
  tar -xzf "$HOME/keyboard-runtime.tar.gz" -C "$stage" &&
  cd "$stage" &&
  source /opt/ros/jazzy/setup.bash &&
  export PYTHONPATH="$PWD:$PWD/ros2/sie_ros2${PYTHONPATH:+:$PYTHONPATH}" &&
  export SIE_STEP76_SOURCE_COMMIT=06a1229b639ac1da686243a189c9c9ec50e2deec &&
  export SIE_STEP76_ARCHIVE_SHA256=5319472e68a93fdc4f7e8118a2f00f091fc91e0c9e80a7472cbf732587dd53bf &&
  /usr/bin/python3 -m tools.diagnostics.step76.keyboard_drive --supervised-powered-test

# Read-only after UART release, with traction disconnected
/usr/bin/python3 -m tools.diagnostics.step76.read_traction_trace
```

Rollback with traction disconnected using the verified image that was installed
before the trial. The uploader accepts the Step 77.7 A image
(`step77-7-recovery`, SHA-256 `1e6087e5b9444c9388422761e82195ba1393d1fc7f7629a8eb16d486b20b84d8`)
and the d13e2b4 load-recovery image
(`load-recovery-rollback`, SHA-256 `6593b478eac4b6e38d533a26365a939ed7260cbdf417ad037e95b09aa4645c17`).
Use `bash "$pkg/upload.sh" <profile> <verified-application.bin>`.
Baseline images and original failure evidence remain available.

## Phase B boundary

Historical Phase B design boundary (physical acceptance remains open). Carry the motion event with provenance through the
Data Contracts after Phase A physical review. World State Manager remains the
sole writer of accepted facts. Task Evaluator assesses feasibility against
current spatial and actuator evidence. Decision Engine can select retreat,
alternative approach, arc or replanning based on that assessment. Nav2 plans
and checks collisions, and UnifiedUart retains sole execution authority.
UNKNOWN remains unknown. Reject reuse of a failed trajectory under the same
conditions by reasoning over new evidence, rather than a fixed attempt count.
ARCH-014 compliance remains OPEN.

## Graphify provenance

Rebuilt code-only from exact executable source `06a1229b639a`.
Local export `../graphify-step78-06a1229b639a`, 9,542 nodes and 25,641
edges. SHA-256 `4e0826a1752e820f8f69eea04d95709812e8acc1cee86cb33fbd69d526032fec`.
Extraction reported 21 partially parsed files and 62 files without symbols.

## Phase A physical review, 2026-12-04

**Accepted scope: supervised manual DIRECT PWM stop and explicit recovery.**
The session manifest `f6a597c16b6b0365da1b135e28acbba396308889cbb9c662e7f4301adbf9615b`
and CTRACE manifest `625c805dc0fddab7714b26dd285a084f9bee5568ef4081af0ae36bae288f83da`
each passed 3/3 checks. Packages `step76_velocity_smooth.v92wjwzk`
and `step77_6_traction.fez6nw26` share boot `74CA1FAAC551FE84`.
The session used executable `06a1229b639ac1da686243a189c9c9ec50e2deec`
and its verified runtime archive. Upload evidence
`step77_6_step78-manual-recovery_upload.MzA0xX` passed 8/8 checks.
Esptool verified the application write of SHA-256
`e313ee020e1cabd8502e94b1fde5415e23b7b1bbd6dcfc622e8ea0e1f8a80d4d`.
The legacy expected digest in qualification.json is a static label, not
device readback. The session itself negotiated `manual_recovery_v1`.

**Video.** Movement and turns on laminate and carpet, floor transitions,
doorway and corridor traversal, and return to the original room.
**Operator attestation.** Contact with obstacles occurred. The operator
saw a stop, released the direction control, acknowledged with Space and
requested another direction. No reboot was needed. Physical contact
avoidance and braking distance were outside the demonstrated scope.
**Protocol.** Seven block events all transitioned through BRAKE to
STOPPED with COAST, zero drive, valid fresh encoder feedback and arm readiness.
All seven were followed by accepted CARM and CPWM_DRIVE in a new epoch.
The Space key itself has no UART message and was attested by the operator.

| Block epoch | Device ms | Reason | Wheel | Settled at ms | New epoch | First requested PWM R/L |
| --- | ---: | --- | --- | ---: | ---: | --- |
| 4 | 98890 | BREAKAWAY_NOT_FOUND | BOTH | 99403 | 5 | 225/225 |
| 41 | 358910 | BREAKAWAY_NOT_FOUND | LEFT | 359373 | 42 | -225/-225 |
| 65 | 403150 | WHEEL_PROGRESS_MISSING | RIGHT | 403654 | 66 | -225/-225 |
| 73 | 423850 | BREAKAWAY_NOT_FOUND | LEFT | 424368 | 74 | -225/-225 |
| 99 | 471910 | WHEEL_PROGRESS_MISSING | RIGHT | 472421 | 100 | 225/225 |
| 101 | 477170 | BREAKAWAY_NOT_FOUND | BOTH | 477686 | 102 | -225/-225 |
| 220 | 1023310 | WHEEL_PROGRESS_MISSING | LEFT | 1023774 | 221 | -225/-225 |

Five first attempts after a block changed both wheel directions from the
failed demand. Two explicitly requested forward again. Both encoders
advanced in the requested direction before the next stop in all seven
cases. The attempt at epoch 100 produced only small progress (+5/+2 ticks
over the sampled span) and was followed by another blockage at epoch 101.
The next backward attempt produced sustained encoder travel. Two in-flight
old-epoch requests (64 and 98) received 409 CONTINUOUS_NOT_ARMED after
blockage. There was no deliberate physical stale replay. Host replay
rejection remains covered by the software regression.

10445 encoder reads yielded one baseline and 10444 valid estimates.
The qualification records 10441 odometry publications, final STOPPED
epoch 288 and no UART owners after close. CTRACE kept cursors 4158–4541
with 4157 overwritten records. Its device window starts at 1137130 ms,
after the final block at 1023310 ms. It corroborates the final epoch and
zero/COAST output, while the block timeline comes from UART and encoder
journals. Original evidence and qualification JSON remain preserved.

## Phase B offline policy checkpoint

Source `02402bee51148f0e4d11f1940617c124817a9b16` prepares a stopped-motion
observation with boot, epochs, fault metadata, pose stamp and failed goal.
World State Manager owns its storage. The offline Task Evaluator uses fresh
pose and connected observed-free space. The Decision Engine can select an
alternative frontier viewpoint and excludes the failed goal cell and attempts
provided by the caller. A selected viewpoint still requires a new native Nav2
plan and collision-checked action. This prototype neither relabels UNKNOWN
nor authorizes motion. Focused policy and execution regressions passed 60/60.

At this offline checkpoint, the operational handoff from UnifiedUart's blocked event and verified settle
to the mission's World State was open; it was subsequently implemented in `a7896c3e527bb2756027fc2a031bdc4d47068e12`. See the current Phase B handoff. Retain the prior action until Nav2
confirms termination, pass a fresh stamped localization observation, and use
a new plan and goal generation before explicit rearm. Test failed cancellation,
stale feedback and repeated blockage before enabling this in the runtime.
The offline policy exercises alternative approaches and does not implement
specific retreat or arc maneuvers.

Graphify code-only rebuild used the exact archive above and produced 9561
nodes and 25695 edges, SHA-256 `51407521a96308b5fa59a5f58574f7c7240d4ecbd541a54410fa9ac3751f9aaa`.
Local export `../graphify-step78-recovery-02402bee5114`.

## Operational continuation

The offline checkpoint above is historical. Phase B is now wired into
the exploration runtime and software verified. Pi Jazzy and physical
qualification are open. [Operational recovery and sixth mission](SIE_STEP78_AUTONOMOUS_MOTION_RECOVERY.md)
