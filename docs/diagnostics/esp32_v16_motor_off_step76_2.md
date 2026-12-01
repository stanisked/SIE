# Step 76.2 — ESP32 v16 motor-off qualification

**FACT.** The operator completed source review of firmware commit
`42502118dc6862a70a87abe7b7196b5bda4dbb1d` and verified application SHA-256
`96442275632077d9e8271d87e8769372979bb2c8fb8cec77c7c0fcc76a6c9498`.
The v16 candidate inhibits continuous drive PWM at its output writer.
The ESP32 reports commanded drive-pin states. Physical braking and the
open v13 braking defect remain outside this qualification.
[Candidate design and braking evidence](continuous_wheel_velocity_v16.md)

## 1. Operator upload after separate authorization

Physically disconnect traction motor power, keep both wheels stationary,
stop motion runners and the Pi wheel-odometry adapter, and retain the
verified v15 firmware and v13 evidence backups. Use the ESP32 programming
adapter at the laptop. Both the LD19 and programming adapters may have
similar CP2102 identifiers. Verify the USB path by observing that the
programming device disappears and reappears when its **laptop USB cable**
is disconnected and reconnected. Keep the programming adapter distinct
from the Pi's LD19 connection. Run the upload block only after confirming
the identified connection and authorization for the upload-related reset.

This application-only upload uses the installed Arduino ESP32 core
3.3.12 esptool 5.3.1 recipe for the default `esp32:esp32:esp32` board. It
writes app0 at `0x10000` and preserves the installed bootloader,
partition table, OTA data and other flash regions. Use it with the
existing default partition layout and app0 deployment used for v15.
Stop for review if that baseline or the connection is in doubt. The
verified application header declares 4 MB, DIO and 80 MHz. The tool
retains the flash settings and verifies the written data with its
normal verification. Only the operator's upload command resets the
target.

```bash
(
  set -euo pipefail
  umask 077
  bin_name=traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity.ino.bin
  bin="$HOME/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/outputs/step76_1/$bin_name"
  expected=96442275632077d9e8271d87e8769372979bb2c8fb8cec77c7c0fcc76a6c9498
  esptool="$HOME/.arduino15/packages/esp32/tools/esptool_py/5.3.1/esptool"
  port=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
  root="$HOME/.local/state/sie/evidence"
  mkdir -p -- "$root"
  evidence=$(mktemp -d "$root/step76_2_v16_upload.XXXXXX")
  printf 'Upload evidence %s\n' "$evidence"
  cd "$evidence"

  finish_upload() {
    rc=$?
    printf '%s\n' "$rc" > upload_exit_code.txt
    find . -maxdepth 1 -type f ! -name SHA256SUMS.txt -print0 |
      sort -z | xargs -0 sha256sum > SHA256SUMS.txt
    sha256sum -c --strict SHA256SUMS.txt
    sha256sum SHA256SUMS.txt
    exit "$rc"
  }
  trap finish_upload EXIT

  cp -- "$bin" "$bin_name"
  chmod 400 -- "$bin_name"
  printf '%s  %s\n' "$expected" "$bin_name" | sha256sum -c --strict | tee image_sha256.log
  "$esptool" --chip esp32 image-info "$bin_name" > image_info.log
  device=$(realpath -e -- "$port")
  [[ "$device" == /dev/ttyUSB* && -c "$device" && -r "$device" && -w "$device" ]]
  udevadm info --query=property --name="$device" > programming_device.log
  printf '%s -> %s\n' "$port" "$device" >> programming_device.log
  [[ "$(realpath -e -- "$port")" == "$device" ]]
  if fuser "$device" > programming_owners.log 2>&1; then
    echo "Programming port is occupied." >&2
    exit 2
  else
    [[ $? -eq 1 && ! -s programming_owners.log ]]
  fi
  "$esptool" --chip esp32 --port "$port" --baud 921600 \
    --before default-reset --after hard-reset write-flash --compress \
    --flash-mode keep --flash-freq keep --flash-size keep 0x10000 "$bin_name" 2>&1 | tee upload.log
)
```

Check exit status 0 and the `upload.log` data verification result. Keep
the upload evidence directory. If upload fails, preserve that result and
keep traction power disconnected. Continue only after a successful
upload and its normal reset.

**v15 recovery option.** Keep the previously verified v15 application
from `abfdde4ada5de1fe92b88196e113de32615805b5` with SHA-256
`7e666c121770651738b49f9a7f6fa97003f0dd1da31db16afd8b6662378b9ac0`.
The app-only v16 write preserves the installed flash layout used by
that deployment. Any return to v15 uses the existing separately
authorized recovery upload and read-only UART2 STATUS verification
with traction power disconnected.
[Verified v15 deployment](wheel_encoder_telemetry_v1.md#deployment-and-evidence-preservation)

## 2. Run the single Pi qualification

Use the following from the laptop with interactive SSH authentication.
The command stages only the runner and its three existing UART
dependencies, verifies the archive on the Pi, and runs on the existing
UART2 connection (`/dev/ttyAMA0`). Keep all other Pi UART clients stopped.
The flag is the operator's attestation that traction power is physically
disconnected and both wheels are stationary. Keep them stationary
throughout. Ctrl+C cancels the test and allows the runner to attempt STOP
and finalize evidence.

```bash
(
  set -euo pipefail
  cd "$HOME/Documents/Codex/2026-11-29/sie-spatial-intelligence-engine-29-11/work/SIE"
  archive=$(mktemp /tmp/sie-step76-2.XXXXXX.tar.gz)
  tar -czf "$archive" \
    tools/diagnostics/step76/motor_off_v16.py \
    ros2/sie_ros2/sie_ros2/wheel_odometry_uart.py \
    firmware/esp32/tools/wheel_encoder_telemetry_v1.py \
    vision_core/tools/uart_http_transport.py
  digest=$(sha256sum "$archive")
  digest=${digest%% *}
  stage=$(ssh elwis@100.70.100.29 \
    'umask 077; root="$HOME/.local/state/sie/deployments"; mkdir -p "$root" && mktemp -d "$root/step76_2_v16.XXXXXX"')
  [[ "$stage" =~ ^/home/elwis/\.local/state/sie/deployments/step76_2_v16\.[[:alnum:]]{6}$ ]]
  scp -- "$archive" "elwis@100.70.100.29:$stage/runner.tar.gz"
  ssh -t elwis@100.70.100.29 "set -eu; cd '$stage';
    echo '$digest  runner.tar.gz' | sha256sum -c --strict;
    tar -xzf runner.tar.gz;
    PYTHONPATH=\$PWD/ros2/sie_ros2:\$PWD python3 -m tools.diagnostics.step76.motor_off_v16 --traction-power-disconnected"
)
```

### Acceptance and evidence

- Preflight requires v16, READY, zero PWM, no active legacy command,
  clear fault and latch fields, inhibited continuous drive, and a fresh
  LEGACY state. The runner obtains its boot ID automatically and checks
  it for every status and sample. The existing UART lease and exclusive
  descriptor are held through the last exchange. The runner checks port
  release after closing.
- Ten initial and ten final stationary samples, plus four intermediate
  samples including one while armed, must be consecutive with increasing
  ESP32 timestamps, unchanged signed totals and clear terminal flags.
  Raw UART request and receipt times are separate from ESP32 sample times.
- The continuous claim blocks legacy MOVE and STEER dispatch. Those
  probes use invalid arguments that cannot request bounded motion.
  Signed controller demands are verified in both directions. Every
  continuous status must show an inhibited gate and zero applied drive
  PWM, with Brake or Coast as appropriate.
- STOP must clear live targets and rotate the epoch while the old
  device lease is still valid. Wrong boot, old epoch, duplicate and
  decreasing sequence, and elapsed deadline must be rejected while
  the valid lease and targets remain unchanged. The watchdog must
  clear the output during UART silence and prevent targets from
  resuming until explicit rearm. The report brackets watchdog
  observation in device time using the last armed status, command
  deadline and first observed Brake status.
- PASS requires a final settled and disarmed state and verified UART
  release. Refusals during active qualification give FAIL. Failed
  preflight gives BLOCKED. After an ambiguous entry or an active
  failure the runner attempts bounded STOP and records whether the
  stopped state was verified. Continuous ownership persists for the
  boot. A repeat starting in LEGACY requires separate reset authorization.

The private Step 76.2 evidence directory under `~/.local/state/sie/`
contains `qualification.json`, `uart_attempts.jsonl`,
`encoder_samples.jsonl` and `SHA256SUMS.txt`. The console reports the
evidence path, manifest digest, and result. Verify it from the laptop
after substituting the exact directory the runner printed.

```bash
ssh -t elwis@100.70.100.29 \
  'cd "$HOME/.local/state/sie/REPLACE_WITH_PRINTED_DIRECTORY_NAME" &&
   sha256sum -c --strict SHA256SUMS.txt && sha256sum SHA256SUMS.txt'
```

This procedure exercises firmware behavior with stationary encoder
feedback and traction power disconnected. Powered tracking and physical
stopping remain open. `navigation_admitted=false` and
`powered_motion_authorized=false`.

## Step 76.2 closure

**DECISION — close as motor-off qualified.** The operator reported PASS,
24/24 consecutive stationary encoder samples, no refusals, boot
`00DA504EF4BA275C`, and final STOPPED at epoch 8. STOP priority,
device-side watchdog, stale rejection and explicit rearm passed.
Continuous drive PWM remained inhibited, and UART ownership was released.
The Pi evidence remains at
`/home/elwis/.local/state/sie/step76_2_v16_motor_off.us65i1fo`.
The operator verified 3/3 manifest entries, with manifest SHA-256
`01f5b21515ee45ff33b384505c89017dcef6cb9ef0c2ca73ccc94b503455174b`.

**FACT — independent source comparison.** The operator-reported file
hashes matched the exact published source at
`be426d3de8622b85c98bb4dea06322a8c5d86dac`.

| Source filename | SHA-256 |
| --- | --- |
| `motor_off_v16.py` | `01253bb5ce75b065d315b5060459f337e505029ecac8009e4ed21a8f4cb8dc5e` |
| `wheel_odometry_uart.py` | `b792bfdc851b471396e5dfcdfa9364520b6f8413099c5ce726e2b4a6e311d546` |
| `wheel_encoder_telemetry_v1.py` | `6728e49d6d3ef052b5a9b30c379e7e7e6ec2a78a1ca4427ebd063fe2a0fe1160` |
| `uart_http_transport.py` | `8800beb8433a1f5896c7d775a16e3bd8b9e9dfdfc03be396b6614bbc872cce69` |

**FACT — verified laptop upload archive.** At
`/home/kestabor/.local/state/sie/evidence/step76_2_v16_upload.HOyGo0`
all 7 entries checked successfully, upload exit was 0, and esptool
verified the 524,608-byte app-only write at `0x10000`. The original
archive remains in place. Its manifest SHA-256 is
`509c45d7cde68ee12c0200845bee25173d76e29051885fbedf0627de616a438b`.
The upload-related reset is recorded. Physical stopping remains
unqualified and the v13 braking defect remains open.

[Step 76.3 unified UART motor-off qualification](unified_uart_step76_3.md)
