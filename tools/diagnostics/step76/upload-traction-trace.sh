#!/usr/bin/env bash
set -euo pipefail
umask 077
# Run only with traction power physically disconnected.
case "${1:-}" in
  candidate)
    expected=e4d4d04313f86b75dcb830123e6588f30bfcb791adcbb68d901f3c64df4aa75a ;;
  low-speed-correction)
    expected=9b6452fff4c5643d43067f684ef9ce95a77fa3605b14222fc53b983ed684e198 ;;
  hardware-aware)
    expected=64d45339daf8440b2a5e384decd0fb649f9769effe0904ed831c15864fcbbd15 ;;
  speed-hysteresis)
    expected=610292d05fd13efb8a7a9de2522bbbc7bf781ed2c529ffc1abb11b9fb5021d80 ;;
  rollback)
    expected=55f4c397d019210bbfe1072203dce34e032e27a00ab7785fb73fc9db2fb73e57 ;;
  *)
    printf 'Usage: %s candidate|low-speed-correction|hardware-aware|speed-hysteresis|rollback /path/to/application.bin\n' "$0" >&2
    exit 2 ;;
esac
[[ $# == 2 ]]
bin=$(realpath -e -- "$2")
bin_name=application.bin
esptool="$HOME/.arduino15/packages/esp32/tools/esptool_py/5.3.1/esptool"
port=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
root="$HOME/.local/state/sie/evidence"
mkdir -p -- "$root"
evidence=$(mktemp -d "$root/step77_6_"$1"_upload.XXXXXX")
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
printf '%s\n' "$1" > upload_mode.txt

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
