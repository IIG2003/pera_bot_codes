#!/usr/bin/env python3
"""Fit the drive model to a calibration drive ('C' task) from the robot's SD card.

  python3 tools/calib/fit_drive.py LOG00012.CSV [--out calib/robot_calib.json]

Fits, per wheel, the model both simulators use (sim/train/motion_bench.cpp, sim/stm32shim/phys_mujoco.cpp):
  driving  tau * dw/dt = G * map(u) - w        map(u) = sign(u) * max(0, (|u| - dz) / (1 - dz))
  coasting tau_c * dw/dt = -w                  (duty 0)
w = wheel speed (rad/s) from the encoder ticks (1400 per wheel turn). G = top wheel speed at full duty (rad/s;
the simulators' omega0 x gain x battery), dz = dead zone, tau / tau_c = time constants.
Also: gyro bias (standing still), wheel track (spins: (vR - vL) / yaw rate), wheel diameter (straight moves
towards a wall: front ToF change vs encoder distance), gyro delay (spins: lag between gyro and encoder yaw rate).
Every value comes with a +- (bootstrap over the drive's segments) so the trainer can centre its random ranges on it.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
from logparse import load   # noqa: E402

TICKS_PER_REV = 1400.0
WHEEL_MM_NOMINAL = 43.8       # stm32h7/app/control/robot_geometry.hpp kWheelMm
TRACK_MM_NOMINAL = 105.0


def dmap(u, dz):
    return np.sign(u) * np.maximum(0.0, (np.abs(u) - dz) / (1.0 - dz))


def simulate(p, t, u, w0):
    G, tau, dz, tau_c = p
    w = np.empty_like(u); w[0] = w0
    for k in range(1, len(u)):
        dt = t[k] - t[k - 1]
        if abs(u[k - 1]) < 1e-3:
            w[k] = w[k - 1] - dt / tau_c * w[k - 1]
        else:
            w[k] = w[k - 1] + dt / tau * (G * dmap(u[k - 1], dz) - w[k - 1])
    return w


def wheel_speed(t, ticks):
    w = np.gradient(ticks * 2 * np.pi / TICKS_PER_REV, t)
    k = np.ones(3) / 3.0                              # light smoothing (ticks are coarse at low speed)
    return np.convolve(w, k, mode='same')


def fit_wheel(t, u, w):
    def res(p):
        return simulate(p, t, u, w[0]) - w
    r = least_squares(res, x0=[12.0, 0.08, 0.05, 0.15], bounds=([2, 0.01, 0.0, 0.02], [40, 0.5, 0.4, 2.0]))
    J = r.jac; dof = max(1, len(w) - 4)
    s2 = float(r.fun @ r.fun) / dof
    try:
        cov = np.linalg.inv(J.T @ J) * s2
        sd = np.sqrt(np.clip(np.diag(cov), 0, None))
    except np.linalg.LinAlgError:
        sd = np.full(4, np.nan)
    rms = float(np.sqrt(np.mean(r.fun ** 2)))
    return r.x, sd, rms


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log')
    ap.add_argument('--out', default='calib/robot_calib.json')
    a = ap.parse_args()
    tasks = [tk for tk in load(a.log) if tk.letter == 'C']
    if not tasks:
        sys.exit('no calibration drive (task C) in this log: send $MOT,C (Studio / OLED) with ~70 cm free in front')
    tk = tasks[-1]
    M = tk.mot
    t = M['t_ms'] / 1000.0
    out = {'source': Path(a.log).name, 'task_s': round(float(t[-1] - t[0]), 1)}
    for side, ui, ti in (('left', 'duty_l', 'ticks_l'), ('right', 'duty_r', 'ticks_r')):
        w = wheel_speed(t, M[ti])
        p, sd, rms = fit_wheel(t, M[ui], w)
        out[f'motor_{side}'] = {'G_rad_s': [round(p[0], 3), round(sd[0], 3)], 'tau_s': [round(p[1], 4), round(sd[1], 4)],
                                'deadzone': [round(p[2], 4), round(sd[2], 4)], 'tau_coast_s': [round(p[3], 4), round(sd[3], 4)],
                                'fit_rms_rad_s': round(rms, 3)}
    # gyro bias: the first still second
    still = (np.abs(M['duty_l']) < 1e-3) & (np.abs(M['duty_r']) < 1e-3) & (t - t[0] < 0.9)
    out['gyro_bias_dps'] = round(float(np.mean(M['gyro_dps'][still])), 3) if still.any() else None
    # wheel track from the spins (gyro scale taken as 1: the MPU-6050 is within +-3 %)
    wl, wr = wheel_speed(t, M['ticks_l']), wheel_speed(t, M['ticks_r'])
    r_mm = WHEEL_MM_NOMINAL / 2.0
    vl, vr = wl * r_mm, wr * r_mm
    spin = (np.abs(M['duty_l'] + M['duty_r']) < 1e-3) & (np.abs(M['duty_l']) > 0.3)
    g = np.deg2rad(M['gyro_dps'] - (out['gyro_bias_dps'] or 0.0))
    if spin.sum() > 20:
        num, den = float(np.sum((vr - vl)[spin] * g[spin])), float(np.sum(g[spin] ** 2))
        out['track_mm_if_wheel_nominal'] = round(num / den, 2)
        # gyro delay: lag (10 ms steps) that best lines the gyro up with the encoder yaw rate
        enc = (vr - vl) / out['track_mm_if_wheel_nominal']
        best = min(range(0, 6), key=lambda L: float(np.sum((g[L:] - enc[:len(enc) - L]) ** 2)))
        out['gyro_delay_ms'] = 10 * best
    # wheel diameter: front ToF vs encoder distance on the straight steps (needs a wall ahead within 1.2 m)
    S = tk.sen
    if len(S.get('t_ms', [])) > 20:
        ts = S['t_ms'] / 1000.0
        tof = S['tof1']
        enc_mm = np.interp(ts, t, (M['ticks_l'] + M['ticks_r']) * 0.5 * np.pi * WHEEL_MM_NOMINAL / TICKS_PER_REV)
        straight = np.interp(ts, t, ((np.abs(M['duty_l'] - M['duty_r']) < 1e-3) & (np.abs(M['duty_l']) > 0.15)).astype(float)) > 0.5
        ok = straight & (tof > 60) & (tof < 1200)
        if ok.sum() > 10:
            A = np.vstack([enc_mm[ok], np.ones(ok.sum())]).T
            k, _ = np.linalg.lstsq(A, tof[ok], rcond=None)[0]
            out['wheel_mm'] = round(WHEEL_MM_NOMINAL * -k, 2)      # tof falls as the encoders count forward
            out['track_mm'] = round(out.get('track_mm_if_wheel_nominal', TRACK_MM_NOMINAL) * -k, 2)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    prev = json.loads(Path(a.out).read_text()) if Path(a.out).exists() else {}
    prev['drive'] = out
    Path(a.out).write_text(json.dumps(prev, indent=1))
    print(json.dumps(out, indent=1))
    print('->', a.out)


if __name__ == '__main__':
    main()
