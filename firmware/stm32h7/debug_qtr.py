#!/usr/bin/env python3
"""Standalone CLI check of live STM32H743 DWT, PE6 (IR), and QTR-8RC raw values (works from any folder!)."""

import socket
import subprocess
import sys
import time

ELF = "/Users/kenura/projects/perabots/stm32h7/build/perabots_stm32h7.elf"


def sym(name):
    out = subprocess.check_output(["arm-none-eabi-nm", ELF], text=True)
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return "0x" + parts[0]
    raise RuntimeError(f"Symbol not found: {name}")


def tcl(sock, cmd):
    sock.sendall((cmd + "\x1a").encode())
    buf = bytearray()
    while True:
        chunk = sock.recv(4096)
        if not chunk:
            break
        buf.extend(chunk)
        if b"\x1a" in chunk:
            break
    return buf.split(b"\x1a", 1)[0].decode(errors="replace").strip()


def connect_or_spawn():
    try:
        return socket.create_connection(("127.0.0.1", 6666), timeout=1), None
    except OSError:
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
        for _ in range(30):
            try:
                return socket.create_connection(("127.0.0.1", 6666), timeout=1), ocd
            except OSError:
                time.sleep(0.1)
        ocd.terminate()
        print("ERROR: Could not connect to ST-Link V2.")
        sys.exit(1)


def main():
    s, ocd = connect_or_spawn()
    a_raw   = sym("g_qtr_raw")
    a_iron  = sym("g_qtr_ir_on")
    a_cmd   = sym("g_qtr_ir_cmd")
    a_tmask = sym("g_tof_mask")
    a_tmm   = sym("g_tof_mm")
    try:
        if len(sys.argv) > 1 and sys.argv[1] in ("on", "off"):
            val = "0x1" if sys.argv[1] == "on" else "0x0"
            tcl(s, "halt")
            tcl(s, f"write_memory {a_cmd} 8 {{{val}}}")
            tcl(s, "resume")
            time.sleep(0.12)
            print(f"Set IR (PE6) = {sys.argv[1].upper()}")

        print("Streaming live STM32 QTR-8RC + 8x VL53L0X ToF (Ctrl+C to stop):")
        while True:
            tcl(s, "halt")
            raw_s  = tcl(s, f"read_memory {a_raw} 16 8").split()
            ir_s   = tcl(s, f"read_memory {a_iron} 8 1").strip()
            tm_s   = tcl(s, f"read_memory {a_tmask} 8 1").strip()
            tmm_s  = tcl(s, f"read_memory {a_tmm} 16 8").split()
            tcl(s, "resume")
            if len(raw_s) == 8 and len(tmm_s) == 8 and ir_s.startswith("0x") and tm_s.startswith("0x"):
                raw = [int(x, 0) for x in raw_s]
                iron = int(ir_s, 0)
                mask = int(tm_s, 0)
                tmm = [int(x, 0) if (mask & (1 << i)) else -1 for i, x in enumerate(tmm_s)]
                print(f"IR={'ON ' if iron else 'OFF'} QTR={raw} | ToF(0x{mask:02X})={tmm}", flush=True)
            time.sleep(0.15)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        s.close()
        if ocd is not None:
            ocd.terminate()
            ocd.wait()


if __name__ == "__main__":
    main()
