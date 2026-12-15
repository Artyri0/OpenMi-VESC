#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="$SCRIPT_DIR/build_m365/out/m365_full_with_boot.bin"

if [ ! -f "$BIN" ]; then
    echo "Missing $BIN. Run: python3 build_m365_boot.py"
    exit 1
fi

echo "Flashing STM32 DRV (bootloader + VESC app) via ST-Link..."
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
    -c "init; reset halt; stm32f1x unlock 0; reset halt; flash write_image erase \"$BIN\" 0x08000000; verify_image \"$BIN\" 0x08000000; reset run; exit"
echo "Done! DRV flashed."
