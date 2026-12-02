"""Live log of the IR bar ADC values, read from the running STM32 over the ST-Link.

The firmware keeps the latest readings in the global `ir` (IR_Data). This
script starts OpenOCD, reads that struct through the debug port while the
program keeps running, prints one line per sample and writes a CSV.

    python tools/ir_log.py                 # 10 samples per second until Ctrl+C
    python tools/ir_log.py --rate 20 --seconds 30 --csv logs/white.csv
"""
import argparse
import csv
import datetime
import os
import pathlib
import shutil
import socket
import struct
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
ELF = ROOT / 'build' / 'perabot_h7.elf'
IR_COUNT = 8
TCL_PORT = 6666

TOOL_DIRS = [
    r'C:\Program Files (x86)\Arm GNU Toolchain arm-none-eabi\14.2 rel1\bin',
    os.path.expandvars(r'%LOCALAPPDATA%\Microsoft\WinGet\Packages'
                       r'\xpack-dev-tools.openocd-xpack_Microsoft.Winget.Source_8wekyb3d8bbwe'
                       r'\xpack-openocd-0.12.0-7\bin'),
]


def find_tool(name):
    path = shutil.which(name)
    if path:
        return path
    for d in TOOL_DIRS:
        p = pathlib.Path(d) / (name + '.exe')
        if p.exists():
            return str(p)
    sys.exit('cannot find %s; is it installed?' % name)


def symbol_addr(name):
    out = subprocess.run([find_tool('arm-none-eabi-nm'), str(ELF)],
                         capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return int(parts[0], 16)
    sys.exit('symbol %s not found in %s; build the firmware first' % (name, ELF))


class OpenOCD:
    """OpenOCD in the background, driven through its TCL port."""

    def __init__(self):
        # OpenOCD's messages go to a file: an unread pipe fills up after a few
        # seconds and then OpenOCD stops answering.
        self.log_path = ROOT / 'logs' / 'openocd.log'
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log = open(self.log_path, 'w')
        self.proc = subprocess.Popen(
            [find_tool('openocd'), '-f', 'interface/stlink.cfg', '-f', 'target/stm32h7x.cfg',
             '-c', 'adapter speed 1800', '-c', 'tcl_port %d' % TCL_PORT,
             '-c', 'gdb_port disabled', '-c', 'telnet_port disabled', '-c', 'init'],
            stdout=self.log, stderr=subprocess.STDOUT)
        deadline = time.time() + 10
        while True:
            try:
                self.sock = socket.create_connection(('127.0.0.1', TCL_PORT), timeout=2)
                self.sock.settimeout(5)
                break
            except OSError:
                if self.proc.poll() is not None:
                    sys.exit('OpenOCD could not open the ST-Link:\n' + self.proc.stderr.read())
                if time.time() > deadline:
                    self.close()
                    sys.exit('OpenOCD did not start')
                time.sleep(0.2)

    def cmd(self, text):
        self.sock.sendall(text.encode() + b'\x1a')
        buf = b''
        while not buf.endswith(b'\x1a'):
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError('OpenOCD closed the connection')
            buf += chunk
        return buf[:-1].decode()

    def read(self, addr, width, count):
        reply = self.cmd('read_memory 0x%08x %d %d' % (addr, width, count))
        try:
            return [int(v, 0) for v in reply.split()]
        except ValueError:
            raise IOError(reply.strip())

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass
        self.proc.terminate()
        try:
            self.proc.wait(3)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.log.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--rate', type=float, default=10.0, help='samples per second (default 10)')
    ap.add_argument('--seconds', type=float, default=0, help='stop after this many seconds (default: run until Ctrl+C)')
    ap.add_argument('--csv', help='CSV file to write (default logs/ir_<date>_<time>.csv)')
    args = ap.parse_args()

    ir = symbol_addr('ir')
    errors = symbol_addr('ir_errors')
    # IR_Data layout: raw[8] u16, norm[8] u16, black_mask u8, line_found u8, lifted u8, pad, position_mm f32
    off_mask = 4 * IR_COUNT
    off_pos = off_mask + 4

    csv_path = pathlib.Path(args.csv) if args.csv else \
        ROOT / 'logs' / datetime.datetime.now().strftime('ir_%Y%m%d_%H%M%S.csv')
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    ocd = OpenOCD()
    print('logging to %s  (Ctrl+C to stop)' % csv_path)
    head = ' '.join('  D%d ' % (k + 1) for k in range(IR_COUNT))
    print('   time  | %s |  volts D1..D8                              | mask     | pos mm | lift | err' % head)
    t0 = time.time()
    period = 1.0 / args.rate
    n = 0
    with open(csv_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s'] + ['raw_D%d' % (k + 1) for k in range(IR_COUNT)] +
                   ['norm_D%d' % (k + 1) for k in range(IR_COUNT)] +
                   ['black_mask', 'line_found', 'lifted', 'position_mm', 'ir_errors'])
        try:
            while True:
                t = time.time() - t0
                if args.seconds and t >= args.seconds:
                    break
                vals = ocd.read(ir, 16, 2 * IR_COUNT)
                raw, norm = vals[:IR_COUNT], vals[IR_COUNT:]
                mask, found, lifted = ocd.read(ir + off_mask, 8, 3)
                pos = struct.unpack('<f', struct.pack('<I', ocd.read(ir + off_pos, 32, 1)[0]))[0]
                err = ocd.read(errors, 32, 1)[0]

                volts = ' '.join('%.2f' % (r * 3.3 / 4095) for r in raw)
                print('%8.2f | %s | %s | %s | %6.1f | %s | %d' % (
                    t, ' '.join('%5d' % r for r in raw), volts,
                    format(mask, '08b')[::-1], (pos + 0.0) if found else float('nan'),
                    ' AIR' if lifted else '    ', err))
                w.writerow(['%.3f' % t] + raw + norm + [mask, found, lifted, '%.2f' % pos, err])
                n += 1
                if n % 10 == 0:
                    f.flush()
                time.sleep(max(0.0, period - (time.time() - t0 - t)))
        except KeyboardInterrupt:
            pass
        finally:
            ocd.close()
    print('\n%d samples saved to %s' % (n, csv_path))


if __name__ == '__main__':
    main()
