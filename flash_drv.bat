@echo off
setlocal
set "BIN=%~dp0build_m365\out\m365_full_with_boot.bin"

if not exist "%BIN%" (
    echo Missing %BIN%. Run: python build_m365_boot.py
    exit /b 1
)

echo Flashing STM32 DRV (bootloader + VESC app) via ST-Link...
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "init; reset halt; stm32f1x unlock 0; reset halt; flash write_image erase \"%BIN:\=/%\" 0x08000000; verify_image \"%BIN:\=/%\" 0x08000000; reset run; exit"
if errorlevel 1 exit /b 1
echo Done! DRV flashed.
