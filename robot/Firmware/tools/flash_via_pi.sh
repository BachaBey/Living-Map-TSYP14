#!/usr/bin/env bash
# Build an ESP32 sketch on this PC and flash it through the Raspberry Pi, where the ESP32 is plugged in.
# Usage (Git Bash, from the robot folder): Firmware/tools/flash_via_pi.sh [env] [ssh host]
#   env defaults to writer (executor for an Executor), host to robot (see ~/.ssh/config).
# esptool runs from the Pi venv ~/living_map/.venv. Stop anything using the serial port on the Pi first.
set -euo pipefail

ENV="${1:-writer}"
HOST="${2:-robot}"
cd "$(dirname "$0")/../.."

PIO="${PIO:-$HOME/.platformio/penv/Scripts/pio.exe}"
"$PIO" run -e "$ENV"

BUILD=".pio/build/$ENV"
BOOT_APP0="$HOME/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin"

ssh "$HOST" 'mkdir -p ~/living_map/flash'
scp -q "$BUILD/bootloader.bin" "$BUILD/partitions.bin" "$BUILD/firmware.bin" "$BOOT_APP0" "$HOST:living_map/flash/"
ssh "$HOST" 'cd ~/living_map/flash && PORT=$(readlink -f /dev/esp32) && \
  ../.venv/bin/esptool --chip esp32 --port "$PORT" --baud 115200 write-flash -z \
    0x1000 bootloader.bin 0x8000 partitions.bin 0xe000 boot_app0.bin 0x10000 firmware.bin'
