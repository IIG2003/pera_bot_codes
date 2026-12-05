#!/usr/bin/env python3
"""
PeraBots 2026 — Wireless Dual-Chip OTA Flasher (ESP32-CAM & STM32H743)
Streams firmware over USB (921600) -> ESP32U Dongle -> ESP-NOW (24 Mbps) -> Robot!

Usage:
  python3 ~/projects/perabots/ota_flash.py stm32          # Build & wirelessly flash STM32H743
  python3 ~/projects/perabots/ota_flash.py esp            # Build & wirelessly flash ESP32-CAM
  python3 ~/projects/perabots/ota_flash.py stm32 --no-build
  python3 ~/projects/perabots/ota_flash.py esp --port /dev/cu.SLAB_USBtoUART
"""
import argparse
import array
import fcntl
import glob
import os
import select
import struct
import subprocess
import sys
import termios
import time
import zlib

ROOT = "/Users/kenura/projects/perabots"
STM32_BIN = f"{ROOT}/stm32h7/build/perabots_stm32h7.bin"
ESP32_BUILD_DIR = f"{ROOT}/esp32cam/build"
ESP32_BIN = f"{ESP32_BUILD_DIR}/esp32cam.ino.bin"

PKT_MAGIC = b"PB"
PKT_OTA_REQ = 0x05
PKT_OTA_ACK = 0x06

SUB_BEGIN = 0x10
SUB_DATA  = 0x11
SUB_END   = 0x12

ACK_OK    = 0x00
ACK_BUSY  = 0x01
ACK_CRC   = 0x02
ACK_FLASH = 0x03
ACK_DONE  = 0x04

CHUNK_SIZE = 224  # 6-byte hdr + 2-byte seq + 224-byte data = 232 bytes (<= 250 ESP-NOW max)
IOSSIOSPEED = 0x80045402  # macOS custom baud ioctl


def find_dongle_port() -> str:
    patterns = [
        "/dev/cu.SLAB_USBtoUART*",
        "/dev/cu.usbserial-*",
        "/dev/cu.wchusbserial*",
        "/dev/cu.usbmodem*",
    ]
    # macOS: CH340 cam ports are cu.wchusbserial* or cu.usbserial-<location id> (1..9 first digit);
    # the CP2102 dongle is cu.SLAB_USBtoUART* or cu.usbserial-<serial no.> ("0001"). Never pick the
    # wired cam when the dongle is plugged in too (that used to happen: plain first-match glob).
    def is_wired_cam(p: str) -> bool:
        if "wchusbserial" in p:
            return True
        tail = p.rsplit("usbserial-", 1)[-1] if "usbserial-" in p else ""
        return tail[:1] in "123456789" and tail[:1] != "" and tail.isdigit()
    hits = [h for pat in patterns for h in sorted(glob.glob(pat))]
    dongles = [h for h in hits if not is_wired_cam(h)]
    if dongles:
        return dongles[0]
    sys.exit("ERROR: No ESP32U dongle found on /dev/cu.* — plug in your ESP32U dongle first.")


def open_serial(port: str, baud: int = 921600) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0  # lflag
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    if sys.platform == "darwin":
        buf = array.array("I", [baud])
        try:
            fcntl.ioctl(fd, IOSSIOSPEED, buf)
        except OSError:
            if os.path.realpath(port).startswith("/dev/cu."):
                raise   # A real USB adapter refusing the baud is an error
            # Pseudo-terminal (SIL simulator's virtual dongle): no baud rate to set
    # Drain stale camera frames. Time-bounded: with the camera streaming, the port is almost never
    # quiet for 20 ms, and the old "until quiet" loop could stall the start of an OTA for minutes.
    # (wait_ack() scans for the ACK pattern, so leftover video bytes are harmless.)
    time.sleep(0.1)
    t_end = time.monotonic() + 0.3
    while time.monotonic() < t_end:
        r, _, _ = select.select([fd], [], [], 0.02)
        if not r:
            break
        try:
            os.read(fd, 65536)
        except BlockingIOError:
            break
    return fd


def send_ota_pkt(fd: int, sub: int, payload: bytes) -> None:
    pkt = PKT_MAGIC + bytes([PKT_OTA_REQ, sub]) + struct.pack("<H", len(payload)) + payload
    view = memoryview(pkt)
    sent = 0
    while sent < len(pkt):
        _, w, _ = select.select([], [fd], [], 1.0)
        if not w:
            raise TimeoutError("USB write timeout")
        n = os.write(fd, view[sent:])
        sent += n


def wait_ack(fd: int, timeout_s: float, accept) -> tuple[int, int] | None:
    """Wait for an ACK that `accept(status, seq)` wants. Other ACKs (late duplicates of an earlier
    retry, still in flight on the radio) are consumed and ignored: taking the first ACK seen made
    OTA_END fail with "unexpected status 0" when a stale DATA ACK arrived after END was sent."""
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        rem = max(0.005, deadline - time.monotonic())
        r, _, _ = select.select([fd], [], [], min(rem, 0.05))
        if r:
            try:
                chunk = os.read(fd, 4096)
                if chunk:
                    buf.extend(chunk)
            except BlockingIOError:
                pass
        # Scan for 'P','B',0x06,<status>,<seq_lo>,<seq_hi>
        while True:
            idx = buf.find(b"PB\x06")
            if idx < 0 or len(buf) < idx + 6:
                break
            status = buf[idx + 3]
            seq = struct.unpack("<H", buf[idx + 4 : idx + 6])[0]
            del buf[: idx + 6]
            if accept(status, seq):
                return status, seq
        if len(buf) > 16384:
            del buf[:-64]
    return None


def send_with_retry(fd: int, sub: int, payload: bytes, expect_seq: int | None,
                    timeout_s: float = 0.5, retries: int = 8, final: bool = False) -> tuple[int, int]:
    """final=True (OTA_END): only DONE / CRC / FLASH answers count; plain OK ACKs are stale."""
    def accept(status, seq):
        if status in (ACK_FLASH, ACK_DONE):
            return True
        if final:
            return status == ACK_CRC
        return status == ACK_OK and (expect_seq is None or seq == expect_seq)

    for attempt in range(1, retries + 1):
        send_ota_pkt(fd, sub, payload)
        res = wait_ack(fd, timeout_s, accept)
        if res is not None:
            status, seq = res
            if status == ACK_FLASH:
                sys.exit(f"\nERROR: Target reported Flash write error at seq={seq}!")
            if status == ACK_CRC and final:
                sys.exit("\nERROR: Target reported CRC-32 mismatch over the received image.")
            return status, seq
        if attempt < retries:
            time.sleep(0.03)
    sys.exit("\nERROR: Wireless OTA timed out waiting for ACK. Check robot power & ESP-NOW link.")


def main() -> None:
    ap = argparse.ArgumentParser(description="PeraBots 2026 Wireless OTA Flasher (ESP-NOW)")
    ap.add_argument("target", choices=["stm32", "esp"], help="Which MCU to update wirelessly")
    ap.add_argument("--port", default="", help="ESP32U dongle serial port (auto-detected if omitted)")
    ap.add_argument("--no-build", action="store_true", help="Skip compiling before flashing")
    args = ap.parse_args()

    if args.target == "stm32":
        if not args.no_build:
            print("[1/3] Building STM32H743 firmware...")
            subprocess.run(["make", "-C", f"{ROOT}/stm32h7"], check=True)
        bin_path = STM32_BIN
        target_id = 2
        label = "STM32H743 (Dual-Bank)"
    else:
        if not args.no_build:
            print("[1/3] Compiling ESP32-CAM firmware...")
            subprocess.run(
                [
                    "arduino-cli", "compile",
                    "--fqbn", "esp32:esp32:esp32cam:PartitionScheme=min_spiffs",
                    "--build-property", f"compiler.cpp.extra_flags=-I{ROOT}/common",
                    "--output-dir", ESP32_BUILD_DIR,
                    f"{ROOT}/esp32cam",
                ],
                check=True,
            )
        bin_path = ESP32_BIN
        target_id = 1
        label = "ESP32-CAM (Dual-Partition)"

    if not os.path.exists(bin_path):
        sys.exit(f"ERROR: Firmware binary not found: {bin_path}")

    data = open(bin_path, "rb").read()
    total_size = len(data)
    crc = zlib.crc32(data) & 0xFFFFFFFF
    total_chunks = (total_size + CHUNK_SIZE - 1) // CHUNK_SIZE

    port = args.port or find_dongle_port()
    print(f"[2/3] Connecting to ESP32U dongle on {port} @ 921600 baud...")
    print(f"      Target: {label} | Size: {total_size:,} B ({total_chunks} chunks) | CRC32: 0x{crc:08X}")
    fd = open_serial(port, 921600)

    t0 = time.monotonic()
    try:
        # 1) OTA_BEGIN (Bank 2 erase on STM32 takes ~1.5s, so allow 4.5s timeout)
        begin_payload = struct.pack("<BII", target_id, total_size, crc)
        print("[3/3] Starting wireless OTA (erasing staging flash)...")
        send_with_retry(fd, SUB_BEGIN, begin_payload, expect_seq=0, timeout_s=4.5, retries=4)

        # 2) OTA_DATA chunks
        for seq in range(total_chunks):
            chunk = data[seq * CHUNK_SIZE : (seq + 1) * CHUNK_SIZE]
            payload = struct.pack("<H", seq) + chunk
            send_with_retry(fd, SUB_DATA, payload, expect_seq=seq, timeout_s=0.45, retries=8)

            if (seq % 10 == 0) or (seq + 1 == total_chunks):
                pct = 100.0 * (seq + 1) / total_chunks
                elapsed = max(0.01, time.monotonic() - t0)
                kbps = ((seq + 1) * CHUNK_SIZE / 1024.0) / elapsed
                bar = "#" * int(pct // 4) + "-" * (25 - int(pct // 4))
                print(f"\r      [{bar}] {pct:5.1f}%  ({seq+1}/{total_chunks})  {kbps:5.1f} KB/s", end="", flush=True)

        # 3) OTA_END -> verify CRC-32 + swap + reboot!
        print("\n      Verifying CRC-32 & rebooting target...")
        end_payload = struct.pack("<BI", target_id, crc)
        status, _ = send_with_retry(fd, SUB_END, end_payload, expect_seq=None, timeout_s=4.5, retries=3, final=True)
        dt = time.monotonic() - t0
        if status == ACK_DONE:
            print(f"SUCCESS! {label} updated wirelessly in {dt:.1f} s and is rebooting now.")
        else:
            sys.exit(f"ERROR: OTA_END returned unexpected status {status}.")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
