#!/usr/bin/env python3
"""Live STM32H743 QTR-8RC 8-Channel IR Sensor Monitor over ST-Link V2 (OpenOCD TCL)."""

import argparse
import socket
import subprocess
import sys
import time


def sym_addr(elf, name):
    out = subprocess.check_output(["arm-none-eabi-nm", elf], text=True)
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return "0x" + parts[0]
    raise RuntimeError(f"Symbol not found: {name}")


def tcl_cmd(sock, cmd):
    sock.sendall((cmd + "\x1a").encode("ascii"))
    buf = bytearray()
    while True:
        chunk = sock.recv(4096)
        if not chunk:
            break
        buf.extend(chunk)
        if b"\x1a" in chunk:
            break
    return buf.split(b"\x1a", 1)[0].decode("utf-8", errors="replace").strip()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--elf", default="build/perabots_stm32h7.elf")
    p.add_argument("--count", type=int, default=0, help="0 = run forever until Ctrl+C")
    args = p.parse_args()

    addr_raw  = sym_addr(args.elf, "g_qtr_raw")
    addr_norm = sym_addr(args.elf, "g_qtr_norm")
    addr_pos  = sym_addr(args.elf, "g_qtr_pos")
    addr_iron = sym_addr(args.elf, "g_qtr_ir_on")

    ocd = subprocess.Popen(
        [
            "openocd",
            "-f", "interface/stlink.cfg",
            "-f", "target/stm32h7x.cfg",
            "-c", "tcl_port 6666",
            "-c", "gdb_port disabled",
            "-c", "telnet_port disabled",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    try:
        sock = None
        for _ in range(30):
            try:
                sock = socket.create_connection(("127.0.0.1", 6666), timeout=1.0)
                break
            except OSError:
                time.sleep(0.1)
        if sock is None:
            print("ERROR: Could not connect to OpenOCD (is ST-Link V2 plugged in?)")
            sys.exit(1)

        print("Live STM32H743 QTR-8RC Monitor (Ctrl+C to stop) — Hold K1 (PE3) to calibrate!")
        print("D1..D8 raw decay time (us: low=white, high=black) + normalized bars:\n")

        n = 0
        bars = " ▁▂▃▄▅▆▇█"
        while args.count == 0 or n < args.count:
            tcl_cmd(sock, "halt")
            raw_s  = tcl_cmd(sock, f"read_memory {addr_raw} 16 8").split()
            norm_s = tcl_cmd(sock, f"read_memory {addr_norm} 16 8").split()
            pos_s  = tcl_cmd(sock, f"read_memory {addr_pos} 16 1").strip()
            ir_s   = tcl_cmd(sock, f"read_memory {addr_iron} 8 1").strip()
            tcl_cmd(sock, "resume")

            if len(raw_s) != 8 or len(norm_s) != 8 or not pos_s.startswith("0x") or not ir_s.startswith("0x"):
                time.sleep(0.15)
                continue

            raw  = [int(x, 0) for x in raw_s]
            norm = [int(x, 0) for x in norm_s]
            pos  = int(pos_s, 0)
            if pos >= 32768:
                pos -= 65536
            iron = int(ir_s, 0)

            glyphs = "".join(bars[min(8, v * 8 // 1000)] for v in norm)
            raw_txt = " ".join(f"{v:4d}" for v in raw)
            print(f"IR={'ON ' if iron else 'OFF'} | raw(us): [{raw_txt}] | [{glyphs}] | pos={pos:+5d}", flush=True)
            n += 1
            time.sleep(0.12)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ocd.terminate()
        ocd.wait()


if __name__ == "__main__":
    main()
