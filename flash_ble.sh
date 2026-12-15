#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SD_HEX="$SCRIPT_DIR/sdk/nRF5_SDK_12.3.0_d7731ad/components/softdevice/s130/hex/s130_nrf51_2.0.1_softdevice.hex"
BOOT_BIN="$SCRIPT_DIR/nrf51_boot/armgcc/_build/nrf51422_xxac.bin"
APP_BIN="$SCRIPT_DIR/nrf51_vesc_dash/armgcc/_build/nrf51422_xxac.bin"
CTRL_BIN="$SCRIPT_DIR/build_m365/out/nrf51_ctrl_page.bin"

for f in "$SD_HEX" "$BOOT_BIN" "$APP_BIN" "$CTRL_BIN"; do
    if [ ! -f "$f" ]; then
        echo "Missing $f. Build nrf51_boot, nrf51_vesc_dash, and run python3 build_m365_boot.py first."
        exit 1
    fi
done

echo "Flashing nRF51822 BLE dashboard (S130 + bootloader + app + ctrl page) via ST-Link..."
openocd -f interface/stlink.cfg -f target/nrf51.cfg \
    -c "init; reset halt; nrf51 mass_erase; program \"$SD_HEX\" verify; flash write_image \"$BOOT_BIN\" 0x37000; verify_image \"$BOOT_BIN\" 0x37000; flash write_image \"$APP_BIN\" 0x1B000; verify_image \"$APP_BIN\" 0x1B000; flash write_image \"$CTRL_BIN\" 0x3FC00; verify_image \"$CTRL_BIN\" 0x3FC00; mww 0x4001E504 1; mww 0x10001014 0x00037000; mww 0x4001E504 0; reset run; exit"
echo "Done! BLE dashboard flashed."
