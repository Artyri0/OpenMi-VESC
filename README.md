> [!WARNING]
> This firmware is provided “as is”. Flashing or using it may damage your scooter, cause unsafe operation, or result in personal injury or property damage. The author accepts no responsibility for any damage, losses, or injuries resulting from its use. You assume all risks when using or flashing this firmware. Verify compatibility and understand the risks before proceeding.

# OpenMi-VESC (Beta)

Native VESC firmware for Xiaomi M365 / Pro scooters:
- **STM32F103 (`SCO_DRV V2.1`)** controller running a modified [Koxx3/SmartESC_STM32_v2](https://github.com/Koxx3/SmartESC_STM32_v2) with native VESC telemetry, BMS readout, 0 km/h start, sensorless motor temp estimation, and fail-safe UART bootloader.
- **nRF51822 (`QFAA`)** custom dashboard firmware (`nrf51_vesc_dash`) replacing the stock Xiaomi BLE protocol with a native VESC BLE NUS bridge (`Xiaomi-VESC`) + TM1637 display driver + dual-slot fail-safe BLE bootloader.

> **Beta notice:** The controller configs currently baked into this repo (`conf_general.c` / `appconf_default.h`) are my raw personal settings for a Xiaomi Pro (10S battery, 30-pole motor, 241 mm wheel). Check and tune your motor/battery/current limits in **VESC Tool** before riding hard.

---

## Hardware & Wiring

An **ST-Link V2** is required for the initial flash of both boards. Connecting it may require soldering temporary wires to the SWD pads. On the stock Xiaomi Pro dashboard, **C2 must be desoldered/removed** to make SWD flashing possible. Do not confuse this with adding a resistor or modifying the controller. After initial setup, both boards support wireless BLE OTA updates (`XDAS` for dashboard, `XESC` for controller).

### Dashboard (BLE board — nRF51822)

On the stock Xiaomi Pro dashboard, **C2** sits on the SWD/reset line and blocks SWD flashing. Desolder or remove **C2** — it has no effect on normal board operation.

![BLE Dashboard SWD Wiring](docs/images/ble_swd.jpg)

Connect ST-Link V2:
- `GND` -> `GND`
- `SWCLK` -> `SWCLK`
- `SWDIO` -> `SWDIO`
- `5V` -> `5V` pin on the 4-pin dashboard connector (or power from scooter)

### Controller (DRV board — STM32F103)

![DRV Controller SWD Wiring](docs/images/drv_swd.jpg)

Connect ST-Link V2:
- `GND` -> `GND`
- `SWCLK` -> `SWCLK`
- `SWDIO` -> `SWDIO`
- `5V` -> `5V`

---

## Flashing (Initial SWD Install)

Install `openocd` (Linux or Windows) and run the scripts for your OS. These scripts use an existing OpenOCD installation; they do not install system packages automatically.

**Linux:**
```bash
chmod +x flash_drv.sh flash_ble.sh
./flash_drv.sh
./flash_ble.sh
```

**Windows:**
```bat
flash_drv.bat
flash_ble.bat
```

## Wireless OTA Updates

The OTA launchers create a local Python virtual environment and install the `bleak` dependency on first use. Python 3 is required. The launchers and flasher output are in English and show an upload progress bar.

**Linux:**
```bash
./flash_dashboard_ota.sh [BLE_ADDRESS]
./flash_controller_ota.sh [BLE_ADDRESS]
```

**Windows:**
```bat
flash_dashboard_ota.bat [BLE_ADDRESS]
flash_controller_ota.bat [BLE_ADDRESS]
```

If no BLE address is supplied, the flasher scans for `Xiaomi-VESC` / `Xiaomi-VESC-DFU`. Firmware packages are in `firmware/`. The dashboard package contains the telemetry update; the controller package is the OpenMi baseline build.

Once flashed, disconnect the ST-Link, plug the dashboard into the scooter, and turn it on.

---

## Credits & License

- STM32 controller base: [Koxx3/SmartESC_STM32_v2](https://github.com/Koxx3/SmartESC_STM32_v2) (VESC-based firmware, **GPL-3.0**)
- Custom `nRF51822` dashboard firmware, `stm32_boot`, and `nrf51_boot`: [ArtyrioLabs/OpenMi-VESC](https://github.com/ArtyrioLabs/OpenMi-VESC) (**GPL-3.0**)
- Nordic `nRF5_SDK_12.3.0` and STMicroelectronics HAL components retain their respective vendor licenses.
