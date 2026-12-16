#!/usr/bin/env python3
"""
Xiaomi-VESC Smart OTA Flasher & Packager (.xpkg)
Distinguishes Dashboard (XDAS -> nRF51822) vs Controller (XESC -> STM32F103) firmware
and flashes safely over BLE NUS (Xiaomi-VESC / Xiaomi-VESC-DFU).
"""
import asyncio
import os
import struct
import sys
import zlib

NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

MAGIC_DASH = b"XDAS"
MAGIC_ESC = b"XESC"
HEADER_FMT = "<4sH4sIII42s"  # 64 bytes total
HEADER_SIZE = 64

COMM_FW_VERSION = 0
COMM_JUMP_TO_BOOTLOADER = 1
COMM_ERASE_NEW_APP = 30
COMM_WRITE_NEW_APP_DATA = 31
COMM_OTA_FINISH = 32
OTA_DASH_BEGIN = 210
OTA_DASH_DATA = 211
OTA_DASH_FINISH = 212


def print_progress(label: str, transferred: int, total: int, width: int = 28):
    total = max(1, total)
    ratio = min(1.0, transferred / total)
    filled = int(width * ratio)
    bar = "#" * filled + "-" * (width - filled)
    print(f"\r  {label}: [{bar}] {ratio * 100:5.1f}% ({transferred}/{total} bytes)", end="", flush=True)


def crc16_ccitt(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
    return c


def vesc_frame(payload: bytes) -> bytes:
    crc = crc16_ccitt(payload)
    if len(payload) <= 255:
        return bytes([2, len(payload)]) + payload + struct.pack(">HB", crc, 3)
    return bytes([3]) + struct.pack(">H", len(payload)) + payload + struct.pack(">HB", crc, 3)


def parse_vesc_frames(buf: bytearray):
    frames = []
    i = 0
    while i <= len(buf) - 6:
        if buf[i] not in (2, 3):
            i += 1
            continue
        if buf[i] == 2:
            plen = buf[i + 1]
            hdr = 2
        else:
            plen = (buf[i + 1] << 8) | buf[i + 2]
            hdr = 3
        total = hdr + plen + 3
        if plen < 1 or i + total > len(buf):
            i += 1
            continue
        if buf[i + total - 1] != 3:
            i += 1
            continue
        pl = bytes(buf[i + hdr : i + hdr + plen])
        rx_crc = (buf[i + hdr + plen] << 8) | buf[i + hdr + plen + 1]
        if crc16_ccitt(pl) == rx_crc:
            frames.append(pl)
            del buf[: i + total]
            i = 0
        else:
            i += 1
    return frames


def pack_xpkg(target: str, bin_path: str, out_path: str, version: str = "1.0.0"):
    magic = MAGIC_DASH if target == "dash" else MAGIC_ESC
    hw_rev = 0x0110 if target == "dash" else 0x0210
    with open(bin_path, "rb") as f:
        payload = f.read()
    pcrc = zlib.crc32(payload) & 0xFFFFFFFF
    ver_bytes = version.encode("ascii")[:4].ljust(4, b"\x00")
    hdr_wo_crc = struct.pack("<4sH4sII", magic, hw_rev, ver_bytes, len(payload), pcrc)
    hcrc = zlib.crc32(hdr_wo_crc) & 0xFFFFFFFF
    header = struct.pack(HEADER_FMT, magic, hw_rev, ver_bytes, len(payload), pcrc, hcrc, b"\x00" * 42)
    with open(out_path, "wb") as f:
        f.write(header + payload)
    print(f"Packed {out_path}: target={magic.decode()} size={len(payload)} crc32=0x{pcrc:08X}")


def unpack_xpkg(xpkg_path: str):
    with open(xpkg_path, "rb") as f:
        raw = f.read()
    if len(raw) <= HEADER_SIZE:
        raise ValueError("File too small to be a valid .xpkg")
    magic, hw_rev, ver_b, psize, pcrc, hcrc, _ = struct.unpack(HEADER_FMT, raw[:HEADER_SIZE])
    if magic not in (MAGIC_DASH, MAGIC_ESC):
        raise ValueError(f"Unknown firmware magic {magic!r} (expected XDAS or XESC)")
    hdr_wo_crc = struct.pack("<4sH4sII", magic, hw_rev, ver_b, psize, pcrc)
    if (zlib.crc32(hdr_wo_crc) & 0xFFFFFFFF) != hcrc:
        raise ValueError("Header CRC32 mismatch!")
    payload = raw[HEADER_SIZE:]
    if len(payload) != psize:
        raise ValueError(f"Payload size mismatch: {len(payload)} != {psize}")
    if (zlib.crc32(payload) & 0xFFFFFFFF) != pcrc:
        raise ValueError("Payload CRC32 mismatch!")
    return magic, hw_rev, payload, pcrc


async def ble_ota(xpkg_path: str, address: str = None):
    from bleak import BleakClient, BleakScanner

    magic, hw_rev, payload, pcrc = unpack_xpkg(xpkg_path)
    target_name = "Dashboard (nRF51822)" if magic == MAGIC_DASH else "Controller (STM32F103)"
    print(f"Verified .xpkg: target={target_name} [{magic.decode()}], size={len(payload)} B, CRC32=0x{pcrc:08X}")

    if not address:
        print("Scanning for Xiaomi-VESC / Xiaomi-VESC-DFU...")
        devs = await BleakScanner.discover(timeout=5.0)
        for d in devs:
            if d.name in ("Xiaomi-VESC", "Xiaomi-VESC-DFU"):
                address = d.address
                print(f"Found {d.name} [{address}]")
                break
        if not address:
            raise RuntimeError("No Xiaomi-VESC or Xiaomi-VESC-DFU device found!")

    rx_buf = bytearray()
    last_notif = [None]

    def on_notify(_, data: bytearray):
        b = bytes(data)
        if last_notif[0] == b:
            last_notif[0] = None
            return
        last_notif[0] = b
        rx_buf.extend(b)

    async def send_cmd(cl, pl: bytes, expect_cmd: int, timeout: float = 4.0) -> bytes:
        for attempt in range(3):
            rx_buf.clear()
            last_notif[0] = None
            pkt = vesc_frame(pl)
            for off in range(0, len(pkt), 19):
                await cl.write_gatt_char(NUS_RX, pkt[off : off + 19], response=False)
                await asyncio.sleep(0.004)
            steps = int(timeout / 0.02)
            for _ in range(steps):
                await asyncio.sleep(0.02)
                for f in parse_vesc_frames(rx_buf):
                    if len(f) > 0 and f[0] == expect_cmd:
                        return f
            if attempt < 2 and expect_cmd in (OTA_DASH_BEGIN, OTA_DASH_DATA, COMM_WRITE_NEW_APP_DATA, COMM_FW_VERSION):
                continue
            raise TimeoutError(f"Timeout waiting for reply to cmd {expect_cmd} (rx={rx_buf.hex()})")

    async with BleakClient(address, timeout=12.0) as cl:
        await cl.start_notify(NUS_TX, on_notify)
        await asyncio.sleep(0.4)

        hw_str = ""
        try:
            fw = await send_cmd(cl, bytes([COMM_FW_VERSION]), COMM_FW_VERSION, timeout=2.0)
            hw_str = fw[3:].split(b"\x00", 1)[0].decode("ascii", errors="replace")
            print(f"Connected target FW hw='{hw_str}'")
        except TimeoutError:
            if magic == MAGIC_ESC:
                raise RuntimeError("No response from STM32 ESC (is the scooter powered on?)")
            print("Note: STM32 did not reply (scooter off or DFU), proceeding with Dashboard (nRF51) self-OTA...")

        if magic == MAGIC_ESC and hw_str == "XDAS-DFU":
            raise RuntimeError("Target is in Dashboard DFU mode (XDAS-DFU) — refusing to flash ESC firmware (XESC)!")

        if magic == MAGIC_DASH:
            print("Starting Dashboard (nRF51) self-OTA into Slot B...")
            ack = await send_cmd(cl, struct.pack(">BII", OTA_DASH_BEGIN, len(payload), pcrc), OTA_DASH_BEGIN, timeout=8.0)
            if len(ack) < 2 or ack[1] != 1:
                raise RuntimeError("OTA_DASH_BEGIN rejected")
            chunk = 240
            for off in range(0, len(payload), chunk):
                part = payload[off : off + chunk]
                ack = await send_cmd(cl, struct.pack(">BI", OTA_DASH_DATA, off) + part, OTA_DASH_DATA, timeout=4.0)
                if len(ack) < 2 or ack[1] != 1:
                    raise RuntimeError(f"OTA_DASH_DATA failed at offset {off}")
                print_progress("Dashboard OTA", off + len(part), len(payload))
            print()
            ack = await send_cmd(cl, struct.pack(">BII", OTA_DASH_FINISH, len(payload), pcrc), OTA_DASH_FINISH, timeout=6.0)
            if len(ack) < 2 or ack[1] != 1:
                raise RuntimeError("OTA_DASH_FINISH CRC verify failed")
            print("Dashboard OTA complete! nRF51 is rebooting and swapping Slot B -> Slot A.")
        else:
            if hw_str != "XESC-BOOT":
                print("Jumping STM32 into UART Bootloader...")
                ack = await send_cmd(cl, bytes([COMM_JUMP_TO_BOOTLOADER]), COMM_JUMP_TO_BOOTLOADER, timeout=3.0)
                await asyncio.sleep(0.4)
            print("Erasing STM32 App Flash...")
            ack = await send_cmd(cl, struct.pack(">BI", COMM_ERASE_NEW_APP, len(payload)), COMM_ERASE_NEW_APP, timeout=10.0)
            if len(ack) < 2 or ack[1] != 1:
                raise RuntimeError("COMM_ERASE_NEW_APP failed")
            chunk = 240
            for off in range(0, len(payload), chunk):
                part = payload[off : off + chunk]
                ack = await send_cmd(cl, struct.pack(">BI", COMM_WRITE_NEW_APP_DATA, off) + part, COMM_WRITE_NEW_APP_DATA, timeout=4.0)
                if len(ack) < 2 or ack[1] != 1:
                    raise RuntimeError(f"COMM_WRITE_NEW_APP_DATA failed at offset {off}")
                print_progress("Controller OTA", off + len(part), len(payload))
            print()
            ack = await send_cmd(cl, struct.pack(">BII", COMM_OTA_FINISH, len(payload), pcrc), COMM_OTA_FINISH, timeout=6.0)
            if len(ack) < 2 or ack[1] != 1:
                raise RuntimeError("COMM_OTA_FINISH CRC verify failed")
            print("Controller OTA complete! STM32 verified CRC32 and rebooted into new firmware.")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage:")
        print("  ota_flasher.py pack <dash|esc> <in.bin> <out.xpkg> [ver]")
        print("  ota_flasher.py flash <file.xpkg> [BLE_MAC]")
        sys.exit(1)
    cmd = sys.argv[1]
    if cmd == "pack":
        pack_xpkg(sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5] if len(sys.argv) > 5 else "1.0.0")
    elif cmd == "flash":
        asyncio.run(ble_ota(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None))
    else:
        print("Unknown command:", cmd)
        sys.exit(1)
