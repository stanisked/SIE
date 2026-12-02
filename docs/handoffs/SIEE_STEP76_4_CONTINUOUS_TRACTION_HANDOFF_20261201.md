# SIEE — Step 76.4 continuous traction handoff (2026-12-01)

**CURRENT CONTINUATION — 2026-12-02.** [Nav2 integration handoff](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next: Nav2 integration and autonomous LiDAR/SLAM exploration of the entire accessible apartment, then return RGB/stereo object detection and distance measurement after confident autonomous movement. Historical checkpoints, original failures and qualification limits below remain unchanged. No general navigation or powered-motion admission.

**Historical checkpoint superseded on 2026-12-02.** Use the [Velocity Smooth working baseline](SIEE_VELOCITY_SMOOTH_HANDOFF_20261202.md) for current continuation. Original failures and candidate history remain below.

## Recovery first

**DECISION — owner, 2026-12-01:** Continue without Codex. ChatGPT reviews sources/evidence, prepares and verifies changes; the operator executes local build/SSH/physical procedures. Use one checkable step at a time. Start a new chat with `восстанови память SIEE`. Read current PROJECT_CONTEXT.md, AI_CONTEXT.md, AGENTS.md, README.md, WORKING_BASELINE, Graphify handoff, spatial navigation handoff, applicable ES/Data Contracts and this document. Verify current GitHub branch and local state; separate FACT / DECISION / HYPOTHESIS / OPEN. Do not run hardware or modify source merely for memory recovery.

Repository: stanisked/SIE. Active branch: codex/siee-three-sensor-spatial-association-v1-20261126. Last executable source checkpoint: `f26589c2e52d71eb1f174a88ca6135c27676ee2f`. Documentation-only commits can follow it. PR #13 stays draft, unmerged, head bdb29621d698d8e3192ef5fc6c0eeff59f6e2c97. Graphify last verified AST 2026-11-16/db8097ea4239dcf45ef7598c831a45648d2498fd; no refresh claimed.

## Owner rules and mission

**ARCH-014 — NO RESTRICTIONS (MUST):** Do not introduce artificial operational, architectural, functional, or experimental restrictions. Adapt to real conditions, identify and remove unnecessary restrictions, preserve essential physical safety mechanisms. Additional restrictions require explicit owner approval. Apply in every implementation and review, together with Task-Sufficient Accuracy, Hardware Independence, Challenge Before Acceptance and reuse of validated experimental knowledge. No mission-length or room cap. First full mobile MVP mission is autonomous exploration and unified mapping of all accessible rooms in the apartment, save map, stop when reachable unexplored goals exhausted, report inaccessible/unknown. Frontier selection is proposed, not frozen contract. Decision Engine uses World State only. Existing camera calibration, geometry, TF and odometry are not to be recalibrated to hide motor-control errors. LD19 Mount v2 plane nominal 465 mm above floor; below-plane obstacle coverage remains open. General navigation_admitted=false; powered_motion_authorized=false. No automatic hardware authorization.

## Confirmed continuity and evidence

Step 75.5c manual motor-off mapping, Mount v2 map, Step 75.6c recorded planning, 75.6d synthetic shutdown correction (original physical FAIL retained), 75.6e recorder-only Controller Server and Step 76 mock are earlier closed milestones within their scopes. Step 76.2 v16 motor-off passed. Step 76.3 v16.1 unified UART/odometry PASS, 93 commands, 86 odometry, 13.28–13.73 Hz commands, 9.43–9.58 Hz encoder data, no refusals, STOPPED epoch 6, UART released. Pi evidence /home/elwis/.local/state/sie/evidence/step76_3_unified_uart.3s629yqv, manifest 5c6d332cb9898753e4031cb3a5147571135faa88e611b3ad3be2a73d8ceb9c3b, 3/3 operator verified. Source d7d5113562aaed2fa4d781f7555b60e590c6fccd. Do not repeat.

**FACT — physical Step 76.4 v16.2 FAIL:** source a547d0013e62c479256425e10834d536c0e54fb2; app 825814bdb563b83c2791cba59714c866741e4528fe8b214158506287c5a4c81d. Pi evidence /home/elwis/.local/state/sie/evidence/step76_4_supervised.xer4xjf_, manifest c87a2cc26c83013956c744f19d388e5fa56441ae21d2565502419ff212a8c396. Ten accepted CVELs then 409 CONTINUOUS_GUARD_REFUSED, FAULT/WHEEL_PROGRESS_MISSING; PWM 94/95, R+1/L0. 160 cap below known loaded breakaway 215–225.

**FACT — physical Step 76.4 v16.3 FAIL:** source f26589c2e52d71eb1f174a88ca6135c27676ee2f, app fd5659e125976d519dc11b8b7c7635c29a5a78e09289594489b8d36ecfe68ea3. Successful upload operator-reported seven OK files, manifest 5c7ad71ddf67097d4befaef139a54c636da54ddb79b39c3705450efed75b59b1. Last reported installed firmware v16.3 (verify at next startup). Pi evidence /home/elwis/.local/state/sie/evidence/step76_4_supervised.rf2b6qp9, laptop /home/kestabor/siee_evidence/step76-4-v16-3-review.sa3ucT/step76_4_supervised.rf2b6qp9, manifest cf7615db3bc1a187d2d3de9f7e25b09d6cfd5c2348059bb8e8ea234d4f6b9a97, 3/3 verified. All 45 CVELs accepted, lease valid, 73 odometry estimates. Planned STOP/settle/rearm succeeded in journal. Pivot +51/-51 ticks/s; L25 reverse ticks then plateau 322 ms, R+17 during plateau. Last software output +180/-182 PWM. Device fault WHEEL_PROGRESS_MISSING, host ENCODER_ODOMETRY_FAULT_LATCHED. Brake command observed during cleanup; actual physical rest not proven. Encoder-derived forward mean 0.04749 vs 0.08 m/s, steering yaw 0.13653 vs 0.24 rad/s. Source audit confirmed lag compensation applied before PWM floor, path lag cleared on Coast, and no running sustain-loss recovery. Mechanical/electrical reason for left progress loss remains unknown.

Historical v4.1 loaded baseline confirms forward/reverse/turns/STOP/square runs (see baseline_manifest.json); do not discard results. Established start PWM180/turn205, +5/20 ms, loaded breakaway215–225, max235, proof15 ticks, start450 ms, R170/L135 loaded running at ~0.14 m/s, turn sustain180, leading/lagging policy. v13 braking remains OPEN (12 additional ticks each side after Brake; archive SHA fb3f661f38cc5e0001635507d9e18e5cb3d6db8478c658df4b0f897a6f4c37cd). No oscilloscope. Preserve original failures and distinguish commanded Brake from actual physical rest.

## Candidate v16.4 — not deployed

Artifacts from ChatGPT conversation:
- engineering-audit.md SHA-256 67c9c590729d33c5fe1daeb50c101ea6966e55792020c8cab54fa6ff36bf4a71 (full audit; original laptop outputs/step76_4_v16_3_audit/engineering-audit.md).
- traction-review.5FnD84.tar.gz SHA-256 16cb8345e894232178102709350c41a483aa3b86fb18631f1ec1906b7831f669 (source archive pinned to f26589c, both raw evidence copies).
- step76_4_v16_4_candidate.patch SHA-256 5dfafd642b8d32d0b708a17c3cff73391acb88bc45cb917a0b73fc79327ba9f6 (12 files, includes proposed diagnostic addendum). Preserve/download and attach to new chat if needed. Not committed to GitHub by this documentation update.

**CANDIDATE / prior ChatGPT verification report:** restored boost after sustain floor, bounded path-lag retention, leading-side pivot reduction, finite recovery from loss of traction within existing 300 ms no-progress/450 ms start budget; no blanket PWM increase. Neutral distinct from explicit STOP, watchdog and FAULT; raw fault tail and wheel-specific diagnostics; no geometry/odometry changes. 6/6 original evidence files, 652 UART frames and 224 odometry estimates verified; 123 targeted tests reported PASS and one ROS-dependent skipped. Idealized PWM-dependent model reproduced failure modes and recovery, not exact mechanical behavior. Local ESP32 compile and ROS hardware execution not performed/confirmed. `SUPERVISED_APPLICATION_SHA256 = None` in candidate runner intentionally awaits actual build digest. Do not substitute v16.3 SHA or claim successful build. Application ID v4_2_uart_shadow_v16_4_continuous_traction. Candidate may still have physical deficits; no automatic powered retry.

## Exact next step: reconcile and compile

Laptop repository: /home/kestabor/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/work/SIE. Pi SSH elwis@100.70.100.29. First inspect `git status --short`, `git rev-parse HEAD`, `git diff --stat`. If patch already applied, do not apply again or discard local work. New documentation-only HEAD supersedes the earlier strict HEAD=f26589c command; verify diff from f26589c contains only nonoverlapping documentation changes before applying patch. If clean, fast-forward to published docs, verify patch SHA and `git apply --check`, then `git apply` and `git diff --check`. The current documentation commit deliberately leaves the patch's 12 paths unchanged.

Compile on laptop with Arduino CLI 1.6.0 / Espressif Arduino core 3.3.12 (verify actual versions), board esp32:esp32:esp32:
```bash
project="$HOME/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11"
cd "$project/work/SIE"
mkdir -p "$project/outputs"
out=$(mktemp -d "$project/outputs/step76_4_v16_4.XXXXXX")
arduino-cli compile --fqbn esp32:esp32:esp32 \
  --build-property 'compiler.cpp.extra_flags=-DSIE_STEP76_4_POWERED=1' \
  --output-dir "$out" \
  firmware/esp32/traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity
sha256sum "$out/"*.ino.bin
printf 'BUILD_DIR=%s\n' "$out"
```
Report build path and SHA. After review bind exact SHA to runner, test/publish coherent source with new commit; launcher stages git archive of HEAD, not uncommitted changes. No flash until build and source provenance are confirmed.

## ESP32 established programming procedure (app-only)

ESP32 DevKit/WROOM32, laptop USB CP2102. Pi UART GPIO14 TX → ESP GPIO16 RX2, GPIO15 RX ← ESP GPIO17 TX2, common GND, Pi /dev/ttyAMA0, 115200 8N1. LD19 on Pi may have same CP2102 identifier: verify physical laptop adapter by disconnect/reconnect. Keep traction motor supply physically disconnected, stop other UART clients and retain previous binaries/evidence. Verify laptop path:
```bash
lsusb | grep -iE 'CP210|Silicon'
ls -l /dev/serial/by-id/
```
Known laptop symlink /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 -> ../../ttyUSB0 (actual enumeration can change). Esptool at $HOME/.arduino15/packages/esp32/tools/esptool_py/5.3.1/esptool. Prior successful upload uses --chip esp32, --baud 921600, --before default-reset, --after hard-reset, write-flash --compress --flash-mode keep --flash-freq keep --flash-size keep 0x10000 <verified .ino.bin>. App-only; no erase-flash/bootloader/partition rewrite. Use `sudo fuser "$device"` (not `fuser --`), verify no owner. Preserve upload exit code, image-info, image SHA, adapter metadata, port owners, upload log, and seven-file SHA256SUMS.txt. Hard resetting via RTS pin plus exit 0 and verified image/write evidence is upload success; checksums alone do not prove physical motion. Use actual new bin path and hash from build, never a placeholder. Full established block in [Step 76.2 upload procedure](../diagnostics/esp32_v16_motor_off_step76_2.md#1-operator-upload-after-separate-authorization); see later corrected fuser note. No full flash or extra calibration.

## Same Step 76.4 physical retry (only after successful upload and owner authorization)

Launch from laptop published checkout: `bash tools/diagnostics/step76/launch-unified-from-laptop.sh --supervised-powered-test`. Pi Jazzy sourced, domain199 localhost, one UART owner. Keep traction disconnected during startup; clear level floor, independent observation/video against fixed reference and accessible physical cutoff. At Forward, steering and STOP prompt connect traction and press Enter; at Watchdog stop prompt confirm physical rest and clear area before Enter. On unexpected behavior immediately cut traction and cancel. Capture complete is not physical STOP qualification; assess independent observation, braking travel/time, raw encoder tail and checksums. No new experimental stages. No autonomous navigation until existing physical safety prerequisites are verified.

## Documentation status

Docs-only handoff update; no executable source, patch application, compile, flash, hardware trial, calibration or Graphify regeneration. Private Drive raw Markdown mirrors are behind GitHub and require content replacement and byte verification. No claim of synchronized mirrors unless readback matches. 
