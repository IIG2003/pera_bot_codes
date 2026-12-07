#!/usr/bin/env python3
"""Read the robot's SD-card log (LOG*.CSV) into per-task tables.

The firmware writes (stm32h7/app/app_main.cpp):
  #EVT,<ms>,<text>                         events ("motion start C", "calib start", "motion off", ...)
  #MOT,t_ms,mode,dutyL*1000,dutyR*1000,ticksL,ticksR,gyro_dps*100,v_estL,v_estR,line_mm*10,heading_cdeg   (100 Hz)
  #SEN,t_ms,tof1..tof8,tof_mask,q1..q8,floor_color                                                         (ToF rate)
  plain CSV rows (10 Hz telemetry)

  python3 tools/calib/logparse.py LOG00012.CSV            -> lists the tasks found
  from logparse import load; tasks = load('LOG00012.CSV')  -> [Task(letter, t0, t1, mot, sen, events)]
"""
import sys
from dataclasses import dataclass, field

import numpy as np

MOT_COLS = ['t_ms', 'mode', 'duty_l', 'duty_r', 'ticks_l', 'ticks_r', 'gyro_dps', 'v_l', 'v_r', 'line_mm', 'heading_deg']
MOT_SCALE = [1, 1, 1e-3, 1e-3, 1, 1, 1e-2, 1, 1, 0.1, 1e-2]
SEN_COLS = ['t_ms'] + [f'tof{i}' for i in range(1, 9)] + ['tof_mask'] + [f'q{i}' for i in range(1, 9)] + ['floor']


@dataclass
class Task:
    letter: str
    t0: int
    t1: int
    mot: dict = field(default_factory=dict)     # column -> np.array
    sen: dict = field(default_factory=dict)
    events: list = field(default_factory=list)  # (ms, text)

    def __repr__(self):
        return (f'Task {self.letter}: {self.t0 / 1000:.1f}..{self.t1 / 1000:.1f} s, {len(self.mot.get("t_ms", []))} #MOT, '
                f'{len(self.sen.get("t_ms", []))} #SEN, {len(self.events)} events')


def _rows(lines, tag, ncol):
    out = []
    for ln in lines:
        if not ln.startswith(tag + ','):
            continue
        v = ln.strip().split(',')[1:]
        if len(v) != ncol:
            continue
        try:
            out.append([float(x) for x in v])
        except ValueError:
            pass
    return np.array(out) if out else np.zeros((0, ncol))


def load(path):
    lines = open(path, errors='replace').read().splitlines()
    events = []
    for ln in lines:
        if ln.startswith('#EVT,'):
            _, ms, text = ln.split(',', 2)
            try:
                events.append((int(ms), text))
            except ValueError:
                pass
    mot = _rows(lines, '#MOT', len(MOT_COLS))
    sen = _rows(lines, '#SEN', len(SEN_COLS))
    tasks, cur = [], None
    for ms, text in events:
        if text.startswith('motion start '):
            if cur:
                cur.t1 = ms; tasks.append(cur)
            cur = Task(text.split()[-1], ms, ms)
        elif text.startswith('motion off') and cur:
            cur.t1 = ms; tasks.append(cur); cur = None
        elif cur:
            cur.events.append((ms, text))
    if cur:
        cur.t1 = int(max(mot[:, 0].max() if len(mot) else cur.t0, cur.t0)); tasks.append(cur)
    for tk in tasks:
        m = (mot[:, 0] >= tk.t0) & (mot[:, 0] <= tk.t1) if len(mot) else np.zeros(0, bool)
        tk.mot = {c: mot[m, i] * MOT_SCALE[i] for i, c in enumerate(MOT_COLS)}
        s = (sen[:, 0] >= tk.t0) & (sen[:, 0] <= tk.t1) if len(sen) else np.zeros(0, bool)
        tk.sen = {c: sen[s, i] for i, c in enumerate(SEN_COLS)}
    return tasks


if __name__ == '__main__':
    for p in sys.argv[1:]:
        print(p)
        for tk in load(p):
            print(' ', tk)
