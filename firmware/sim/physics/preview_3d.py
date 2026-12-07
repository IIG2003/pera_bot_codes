#!/usr/bin/env python3
"""Live 3D MuJoCo Physics Preview running your REAL PeraBots_UC submission algorithms!

Bridges Webots `controller.Robot` directly onto MuJoCo (`perabots_visual.xml`) so your actual
unmodified `PeraBots_UC/controllers/main_controller/main_controller.py` (OccupancyGrid + A* +
clearance-aware smoothing + Pure Pursuit + Frontier Maze Exploration + Arc Corners + Stall
Fail-Safe + Tile Counting + Majority LED) drives your real Option 2: Mars Rover CAD robot
through the full 3D competition arena in real MuJoCo physics!

Run (fish):
  cd ~/projects/perabots; and uv run --python 3.12 --with mujoco mjpython sim/physics/preview_3d.py --scene start
  # Scenes: start (Trial 1 -> Trial 2), maze (Trial 2), line (Trial 3)
  # Add --speed 2.0 for 2x fast-forward playback!
"""
import argparse
import importlib.util
import json
import math
import os
import shutil
import subprocess
import sys
import time
import types
from pathlib import Path

import mujoco
try:
    import mujoco.viewer
except ImportError:   # plain python (no mjpython): fine for --video and --headless-check
    pass
import numpy as np

HERE = Path(__file__).resolve().parent
XML_PATH = HERE / 'perabots_d3.xml'   # Design 3 Slim (export_design3.py); Design 2: perabots_visual.xml
SCENES_PATH = HERE / 'scenes.json'
SUBMISSION_CTRL = Path('/Users/kenura/work/projects/PeraBots_UC/controllers/main_controller/main_controller.py')

BASIC_STEP_MS = 16

# Exact 8 physical VL53L0X sensors on our Design 3 Mars Rover (matching perabots_d3.xml tof1..tof8!)
REAL_8_TOF_NAMES = frozenset({
    'ds_f0',          # tof1: ds_f     (0 deg)
    'ds_cl',          # tof2: ds_fl45  (+45 deg)
    'ds_cr',          # tof3: ds_fr45  (-45 deg)
    'ds_left_front',  # tof4: ds_fl70  (+70 deg)
    'ds_right_front', # tof5: ds_fr70  (-70 deg)
    'ds_l',           # tof6: ds_l     (+90 deg)
    'ds_r',           # tof7: ds_r     (-90 deg)
    'ds_rear',        # tof8: ds_b     (180 deg)
})
# 4 Optical Virtual-LiDAR rays inside the OV3660 Mars Rover Camera's 66-deg HFOV (-33..+33 deg, 0.12..0.68 m):
# Powered by esp32cam/src/vision_cv.cpp (sees matte-black cubes cleanly past VL53L0X's 0.42 m IR cap, fills +-22 deg gap!)
CAMERA_OPTICAL_RAY_NAMES = frozenset({
    'ds_fl15', 'ds_fr15', 'ds_fl30', 'ds_fr30',
})


class _MuJoCoMotor:
    def __init__(self, idx: int, state: dict):
        self._idx = idx
        self._state = state

    def setPosition(self, _pos: float):
        pass

    def setVelocity(self, rad_s: float):
        self._state['w_cmd'][self._idx] = float(rad_s)


class _MuJoCoEncoder:
    def __init__(self, qpos_adr: int, data):
        self._adr = qpos_adr
        self._data = data

    def enable(self, _ms: int):
        pass

    def getValue(self) -> float:
        return float(self._data.qpos[self._adr])


class _MuJoCoIMU:
    def __init__(self, rq: int, data):
        self._rq = rq
        self._data = data

    def enable(self, _ms: int):
        pass

    def getRollPitchYaw(self):
        qw, qx, qy, qz = self._data.qpos[self._rq + 3 : self._rq + 7]
        sinr = 2.0 * (qw * qx + qy * qz)
        cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
        roll = math.atan2(sinr, cosr)
        sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
        pitch = math.asin(sinp)
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny, cosy)
        return (roll, pitch, yaw)


class _MuJoCoDistanceSensor:
    def __init__(self, name: str, ctx: dict):
        self._name = name
        self._ctx = ctx
        self._geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)  # arena geoms only (group 0)
        self._geomid = np.zeros(1, dtype=np.int32)

    def enable(self, _ms: int):
        pass

    def getValue(self) -> float:
        cfg = self._ctx['cfg']
        rmax = cfg.DISTANCE_SENSOR_MAXIMUM_RANGE_METERS
        is_cam_ray = self._name in CAMERA_OPTICAL_RAY_NAMES
        if self._ctx['strict_8_tof'] and self._name not in REAL_8_TOF_NAMES and not is_cam_ray:
            return rmax  # rear phantom Webots beam disabled in strict real-hardware mode!
        sx, sy, sang = cfg.DISTANCE_SENSOR_MOUNTING_POSES[self._name]
        model, data, rq, rbid = self._ctx['model'], self._ctx['data'], self._ctx['rq'], self._ctx['rbid']
        x, y = float(data.qpos[rq]), float(data.qpos[rq + 1])
        qw, qx, qy, qz = data.qpos[rq + 3 : rq + 7]
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        cy, syaw = math.cos(yaw), math.sin(yaw)
        # Sensor origin in world frame (z = 0.045 m = mid-height of 100 mm walls/obstacles)
        px = x + sx * cy - sy * syaw
        py = y + sx * syaw + sy * cy
        ang = yaw + sang
        pos = np.array([px, py, 0.045], dtype=np.float64)
        vec = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
        self._geomid[0] = -1
        d = mujoco.mj_ray(model, data, pos, vec, self._geomgroup, 1, rbid, self._geomid)
        if d < 0:
            return rmax
        gid = int(self._geomid[0])
        if is_cam_ray:
            # OV3660 optical virtual LiDAR: sees matte-black cubes cleanly out to 0.68 m with ~8 mm perspective noise!
            if d > 0.68:
                return rmax
            d = max(0.06, float(d) + float(self._ctx['rng'].normal(0.0, 0.008)))
            return min(rmax, float(d))
        # Realistic VL53L0X physics: matte-black surfaces absorb IR (shorter effective range ~0.42 m) + ±4 mm noise
        eff_max = rmax
        if self._ctx['strict_8_tof'] and gid >= 0:
            if float(np.max(model.geom_rgba[gid][:3])) < 0.15:
                eff_max = min(rmax, 0.42)
        if d > eff_max:
            return rmax
        if self._ctx['strict_8_tof']:
            d = max(0.015, float(d) + float(self._ctx['rng'].normal(0.0, 0.004)))
        return min(rmax, float(d))


class _MuJoCoFloorCamera:
    def __init__(self, ctx: dict):
        self._ctx = ctx
        self._geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._geomid = np.zeros(1, dtype=np.int32)

    def enable(self, _ms: int):
        pass

    def getImage(self):
        cfg = self._ctx['cfg']
        model, data, rq, rbid = self._ctx['model'], self._ctx['data'], self._ctx['rq'], self._ctx['rbid']
        x, y = float(data.qpos[rq]), float(data.qpos[rq + 1])
        qw, qx, qy, qz = data.qpos[rq + 3 : rq + 7]
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        lead = cfg.CAMERA_FORWARD_OFFSET_METERS
        pos = np.array([x + lead * math.cos(yaw), y + lead * math.sin(yaw), 0.02], dtype=np.float64)
        vec = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        self._geomid[0] = -1
        mujoco.mj_ray(model, data, pos, vec, self._geomgroup, 1, rbid, self._geomid)
        gid = int(self._geomid[0])
        if gid < 0:
            return (0, 0, 0)
        r, g, b = model.geom_rgba[gid][:3]
        return (int(round(r * 220)), int(round(g * 220)), int(round(b * 220)))

    @staticmethod
    def imageGetRed(img, _w, _x, _y): return img[0]
    @staticmethod
    def imageGetGreen(img, _w, _x, _y): return img[1]
    @staticmethod
    def imageGetBlue(img, _w, _x, _y): return img[2]


class _MuJoCoLED:
    def __init__(self, name: str):
        self._name = name
        self._val = 0

    def set(self, val: int):
        if val != self._val:
            self._val = val
            print(f'[LED] {self._name} = {"ON" if val else "OFF"}', flush=True)


def draw_sensor_rays(viewer, ctx: dict):
    """Render live VL53L0X laser rays + downward floor-camera ray inside MuJoCo's 3D viewer!"""
    scn = viewer.user_scn
    scn.ngeom = 0
    cfg = ctx['cfg']
    if cfg is None:
        return
    model, data, rq, rbid = ctx['model'], ctx['data'], ctx['rq'], ctx['rbid']
    x, y = float(data.qpos[rq]), float(data.qpos[rq + 1])
    qw, qx, qy, qz = data.qpos[rq + 3 : rq + 7]
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    cy, syaw = math.cos(yaw), math.sin(yaw)
    geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    geomid = np.zeros(1, dtype=np.int32)
    rmax = cfg.DISTANCE_SENSOR_MAXIMUM_RANGE_METERS

    # Draw the 8 primary VL53L0X laser rays (red when < 0.16 m hit, yellow < 0.30 m, green open)
    show_names = ('ds_f0', 'ds_cl', 'ds_cr', 'ds_left_front', 'ds_right_front', 'ds_l', 'ds_r', 'ds_rear')
    for nm in show_names:
        if nm not in cfg.DISTANCE_SENSOR_MOUNTING_POSES or scn.ngeom >= scn.maxgeom:
            continue
        sx, sy, sang = cfg.DISTANCE_SENSOR_MOUNTING_POSES[nm]
        px = x + sx * cy - sy * syaw
        py = y + sx * syaw + sy * cy
        ang = yaw + sang
        p0 = np.array([px, py, 0.045], dtype=np.float64)
        vec = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
        d = mujoco.mj_ray(model, data, p0, vec, geomgroup, 1, rbid, geomid)
        dist = rmax if (d < 0 or d > rmax) else float(d)
        p1 = p0 + vec * dist
        rgba = np.array([1.0, 0.15, 0.15, 0.9] if dist < 0.16 else [1.0, 0.85, 0.1, 0.8] if dist < 0.30 else [0.15, 0.95, 0.35, 0.55], dtype=np.float32)
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).flatten(), rgba)
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0018, p0, p1)
        scn.ngeom += 1

    # Draw the OV3660 Mars Rover Camera optical virtual-LiDAR rays (cyan!) + downward floor-tile ray
    for nm in ('ds_fl30', 'ds_fl15', 'ds_fr15', 'ds_fr30'):
        if nm not in cfg.DISTANCE_SENSOR_MOUNTING_POSES or scn.ngeom >= scn.maxgeom:
            continue
        sx, sy, sang = cfg.DISTANCE_SENSOR_MOUNTING_POSES[nm]
        ang = yaw + sang
        c0 = np.array([x + 0.034 * cy, y + 0.034 * syaw, 0.158], dtype=np.float64)
        p_ray = np.array([x + sx * cy - sy * syaw, y + sx * syaw + sy * cy, 0.045], dtype=np.float64)
        vec = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
        d = mujoco.mj_ray(model, data, p_ray, vec, geomgroup, 1, rbid, geomid)
        dist = 0.68 if (d < 0 or d > 0.68) else float(d)
        c1 = p_ray + vec * dist
        c1[2] = 0.025 if dist < 0.68 else 0.003
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).flatten(),
                            np.array([0.1, 0.85, 1.0, 0.55 if dist >= 0.68 else 0.85], dtype=np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0014, c0, c1)
        scn.ngeom += 1


def make_mujoco_robot_class(ctx: dict):
    class MuJoCoWebotsRobot:
        def __init__(self):
            self._ctx = ctx
            self._t_sim = 0.0
            self._last_wall = time.perf_counter()
            self._devices = {
                'left_wheel_motor':  _MuJoCoMotor(0, ctx),
                'right_wheel_motor': _MuJoCoMotor(1, ctx),
                'left_wheel_sensor':  _MuJoCoEncoder(ctx['l_qpos'], ctx['data']),
                'right_wheel_sensor': _MuJoCoEncoder(ctx['r_qpos'], ctx['data']),
                'imu':       _MuJoCoIMU(ctx['rq'], ctx['data']),
                'floor_cam': _MuJoCoFloorCamera(ctx),
                'led_blue':  _MuJoCoLED('BLUE'),
                'led_green': _MuJoCoLED('GREEN'),
            }

        def getBasicTimeStep(self):
            return BASIC_STEP_MS

        def getDevice(self, name: str):
            if name in self._devices:
                return self._devices[name]
            if name in self._ctx['cfg'].DISTANCE_SENSOR_MOUNTING_POSES:
                dev = _MuJoCoDistanceSensor(name, self._ctx)
                self._devices[name] = dev
                return dev
            return None

        def step(self, ms: int) -> int:
            viewer = self._ctx['viewer']
            if viewer is not None and not viewer.is_running():
                return -1
            max_s = self._ctx['max_sim_seconds']
            if max_s is not None and self._t_sim >= max_s:
                return -1

            model, data = self._ctx['model'], self._ctx['data']
            dt = model.opt.timestep
            n_sub = max(1, int(round((ms / 1000.0) / dt)))
            l_dof, r_dof = self._ctx['l_dof'], self._ctx['r_dof']
            wl_cmd, wr_cmd = self._ctx['w_cmd']
            w_int = self._ctx['w_int']
            # Stable GA12-N20 PI velocity controller (with reflected gearbox armature=5e-4 -> kp*dt/I = 0.024 << 1!)
            kp, ki, tau_max = 0.012, 0.06, 0.12

            for _ in range(n_sub):
                el = wl_cmd - data.qvel[l_dof]
                er = wr_cmd - data.qvel[r_dof]
                w_int[0] = float(np.clip(w_int[0] + el * dt, -1.5, 1.5))
                w_int[1] = float(np.clip(w_int[1] + er * dt, -1.5, 1.5))
                if abs(wl_cmd) < 1e-4: w_int[0] = 0.0
                if abs(wr_cmd) < 1e-4: w_int[1] = 0.0
                data.ctrl[0] = float(np.clip(kp * el + ki * w_int[0], -tau_max, tau_max))
                data.ctrl[1] = float(np.clip(kp * er + ki * w_int[1], -tau_max, tau_max))
                mujoco.mj_step(model, data)

            self._t_sim += ms / 1000.0
            if viewer is not None:
                draw_sensor_rays(viewer, self._ctx)
                viewer.sync()
                target_dt = (ms / 1000.0) / self._ctx['speed']
                rem = target_dt - (time.perf_counter() - self._last_wall)
                if rem > 0:
                    time.sleep(rem)
                self._last_wall = time.perf_counter()
            return 0

    return MuJoCoWebotsRobot


def calibrate_for_mars_rover(cfg):
    """Adapt PeraBots_UC RobotConfiguration dimensions to our real Design 3: Ultra-Slim 124 mm Mars Rover."""
    cfg.WHEEL_RADIUS_METERS                    = 0.0219
    cfg.WHEEL_TRACK_WIDTH_METERS               = 0.105     # Design 3 narrow 105 mm track!
    cfg.AXLE_FORWARD_OFFSET_METERS             = 0.008
    cfg.MAXIMUM_WHEEL_SPEED_RADIANS_PER_SECOND = 10.5      # ~0.23 m/s
    cfg.MAXIMUM_SPEED_METERS_PER_SECOND        = 0.21
    cfg.MAZE_CRUISE_SPEED_METERS_PER_SECOND    = 0.20
    cfg.ARC_SPEED_METERS_PER_SECOND            = 0.14
    cfg.ARC_CORNERS_ENABLED                    = 0         # crisp in-place pivots (204 mm spin dia inside 238 mm cell!)
    cfg.PIVOT_MAXIMUM_TURN_RATE_RADIANS_PER_SECOND = 3.2   # gentler pivot rate -> zero tire slip / corner clipping!
    cfg.PIVOT_PROPORTIONAL_GAIN                = 10.0
    cfg.PRINT_PROGRESS                         = True

    # Exact physical CAD mounting poses for our 8 VL53L0X sensors on Design 3 (make_option3_slim.TOF3):
    cfg.DISTANCE_SENSOR_MOUNTING_POSES = {
        "ds_f0":          ( 0.0361,  0.0000,  0.0000),  # tof1: ds_f     (0 deg)
        "ds_fl15":        ( 0.0360,  0.0140,  0.2618),  # (disabled in strict 8-ToF mode)
        "ds_fl30":        ( 0.0340,  0.0260,  0.5236),  # (disabled in strict 8-ToF mode)
        "ds_fr15":        ( 0.0360, -0.0140, -0.2618),  # (disabled in strict 8-ToF mode)
        "ds_fr30":        ( 0.0340, -0.0260, -0.5236),  # (disabled in strict 8-ToF mode)
        "ds_cl":          ( 0.0305,  0.0385,  0.7854),  # tof2: ds_fl45  (+45 deg)
        "ds_cr":          ( 0.0305, -0.0385, -0.7854),  # tof3: ds_fr45  (-45 deg)
        "ds_left_front":  (-0.0205,  0.0525,  1.2217),  # tof4: ds_fl70  (+70 deg)
        "ds_right_front": (-0.0205, -0.0525, -1.2217),  # tof5: ds_fr70  (-70 deg)
        "ds_l":           (-0.0440,  0.0531,  1.5708),  # tof6: ds_l     (+90 deg)
        "ds_r":           (-0.0440, -0.0531, -1.5708),  # tof7: ds_r     (-90 deg)
        "ds_rear":        (-0.0866,  0.0000,  3.1416),  # tof8: ds_b     (180 deg)
        "ds_rear_left":   (-0.0700,  0.0480,  2.3562),  # (disabled in strict 8-ToF mode)
        "ds_rear_right":  (-0.0700, -0.0480, -2.3562),  # (disabled in strict 8-ToF mode)
        "ds_left_rear":   (-0.0440,  0.0531,  1.9635),  # (disabled in strict 8-ToF mode)
        "ds_right_rear":  (-0.0440, -0.0531, -1.9635),  # (disabled in strict 8-ToF mode)
    }
    # Centered against 238 mm clear maze walls (0.119 m half-cell) using Design 3 sensor positions:
    cfg.SIDE_SENSOR_READING_WHEN_CENTERED_AGAINST_WALL_METERS   = 0.119 - 0.0531  # 0.0659 m
    cfg.FRONT_SENSOR_READING_WHEN_CELL_CENTER_FACES_WALL_METERS = 0.119 - 0.0361  # 0.0829 m
    cfg.WALL_DETECTION_THRESHOLD_METERS                         = 0.150
    # Heavy Phase 1 corner protection sized for Design 3 (62 mm half-width -> 33 mm extra margin around corners!)
    cfg.NORMAL_INFLATION_RADIUS_METERS  = 0.095
    cfg.TIGHT_INFLATION_RADIUS_METERS   = 0.075
    cfg.CLEARANCE_PENALTY_RADIUS_METERS = 0.160
    cfg.STOP_DISTANCE_METERS            = 0.085
    cfg.STALL_CONTACT_DISTANCE_METERS   = 0.055


def set_robot_pose(model, data, rq: int, x: float, y: float, heading_deg: float):
    mujoco.mj_resetData(model, data)
    q = data.qpos
    q[rq + 0], q[rq + 1], q[rq + 2] = x, y, 0.002
    a = math.radians(heading_deg) * 0.5
    q[rq + 3], q[rq + 4], q[rq + 5], q[rq + 6] = math.cos(a), 0.0, 0.0, math.sin(a)
    mujoco.mj_forward(model, data)


# ------------------------------------------------------------------ trained-controller replays (sim/train)
ROOT = HERE.parent.parent
TASKS = {'drive': 0, 'curve': 1, 'grid': 2, 'turn': 3}


def record_demo(name, task, seed, naive=False):
    """Run the controller once in MuJoCo physics (sim/bin/motion_bench) and save the motion."""
    params = ROOT / 'sim' / 'train' / 'out' / f'{name}_params.txt'
    if not params.exists():
        raise SystemExit(f'{params} not found: train first (uv run --with cma --with numpy python sim/train/tune.py {name})')
    out = ROOT / 'sim' / 'train' / 'out' / f'demo_{name}_{task}_{seed}.json'
    env = dict(os.environ, **({'MB_NAIVE': '1'} if naive else {}))   # turn task: plain spin instead of plan_spin
    if naive:
        out = out.with_name(out.stem + '_naive.json')
    subprocess.run([str(ROOT / 'sim' / 'bin' / 'motion_bench'), 'record', str(params), str(TASKS[task]), str(seed), str(out)],
                   cwd=ROOT, check=True, env=env)
    return out


def test_floor_model(track, line_w, walls=()):
    """The visual robot on a plain test floor (arena removed) with the scenario's line taped down."""
    keep = []
    in_piece = False
    for line in XML_PATH.read_text(encoding='utf-8').splitlines():
        t = line.strip()
        if 'class="arena"' in t and t.startswith('<geom'):
            continue                                   # arena floors, walls, obstacles
        if t.startswith('<body name="board_') or t.startswith('<body name="piece_'):
            continue                                   # loose pieces (one-line bodies)
        keep.append(line)
        if t == '<asset>':
            keep.append('    <texture name="tf" type="2d" builtin="checker" rgb1="0.96 0.96 0.96" rgb2="0.89 0.89 0.91" '
                        'width="512" height="512"/>')
            keep.append('    <material name="tf" texture="tf" texrepeat="20 20"/>')
        if t.startswith('<light'):
            keep.append('    <geom name="test_floor" type="plane" size="30 30 0.1" material="tf" group="0"/>')
            for (x, y, z, hx, hy, hz) in walls:              # maze test cell (white walls, like the arena)
                keep.append(f'    <geom type="box" size="{hx} {hy} {hz}" pos="{x} {y} {z}" rgba="0.97 0.97 0.97 1" group="0"/>')
            for i in range(len(track) - 1):
                (x0, y0), (x1, y1) = track[i], track[i + 1]
                L = math.hypot(x1 - x0, y1 - y0)
                if L < 1e-6:
                    continue
                keep.append(f'    <geom type="box" size="{L / 2 + 0.0012:.5f} {line_w / 2:.5f} 0.0003" '
                            f'pos="{(x0 + x1) / 2:.5f} {(y0 + y1) / 2:.5f} 0.0003" '
                            f'euler="0 0 {math.degrees(math.atan2(y1 - y0, x1 - x0)):.3f}" '
                            f'rgba="0.03 0.03 0.03 1" contype="0" conaffinity="0" group="0"/>')
    tmp = HERE / '_replay_tmp.xml'                     # same folder: mesh paths stay valid
    tmp.write_text('\n'.join(keep), encoding='utf-8')
    try:
        return mujoco.MjModel.from_xml_path(str(tmp))
    finally:
        tmp.unlink(missing_ok=True)


def describe(rec):
    r, w = rec['result'], rec['world']
    task = {v: k for k, v in TASKS.items()}[rec['kind']]
    if task == 'turn':
        what = f'maze turn {rec["turn_deg"]:+.0f} deg' + (' (dead end: reverse out first)' if abs(rec['turn_deg']) > 100 else '')
        res = f'touched a wall in {rec["hits"]} control steps, heading error {r["head_err_deg"]:.1f} deg'
    elif task == 'drive':
        m = rec['moves']
        what = f'move {m[0]:.0f} mm, turn {m[1]:.0f} deg, move {m[2]:.0f} mm, turn {m[3]:.0f} deg'
        res = f'ended {r["pos_err_mm"]:.1f} mm / {r["head_err_deg"]:.1f} deg from target'
    else:
        what = f'{task} line, {rec["line_w"] * 1000:.0f} mm wide'
        res = f'RMS {r["rms_mm"]:.2f} mm off the line, worst {r["max_off_mm"]:.1f} mm'
    world = ('carrying a 40 g block, ' if rec.get('carry') else '') + (f'payload x{w["mass_k"]:.2f}, CoG {w["cog_dx_mm"]:+.1f} mm, grip {w["grip"]:.2f}, '
             f'motors L{w["motor_l"]:.2f} R{w["motor_r"]:.2f}, battery {w["battery"]:.2f}')
    status = 'FINISHED' if r['finished'] else ('TIPPED' if r['tipped'] else 'did not finish')
    return what, f'{status} in {r["time_s"]:.1f} s, {res}, max pitch {r["max_pitch_deg"]:.1f} deg', world


def replay(path, video=None):
    rec = json.loads(Path(path).read_text())
    model = test_floor_model(rec['track'], rec.get('line_w', 0.02), rec.get('walls', []))
    data = mujoco.MjData(model)
    rq = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'robot_free')])
    wq = [int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]) for n in ('wheel_left', 'wheel_right')]
    robot_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'robot')
    frames = rec['frames']
    what, result, world = describe(rec)
    print(f'{Path(path).name}: {what}\n  {result}\n  world: {world}')

    def pose(f):
        data.qpos[rq:rq + 7] = f[1:8]
        data.qpos[wq[0]], data.qpos[wq[1]] = f[8], f[9]
        mujoco.mj_forward(model, data)

    def trail(scn, upto):   # append the path the robot really drove so far (orange) to a scene
        pts = [f[1:3] for f in frames[:upto + 1:4]]
        for a, b in zip(pts, pts[1:]):
            if scn.ngeom >= scn.maxgeom:
                break
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9),
                                np.array([1.0, 0.45, 0.0, 0.9], dtype=np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.002,
                                 np.array([a[0], a[1], 0.001]), np.array([b[0], b[1], 0.001]))
            scn.ngeom += 1

    if video:
        renderer = mujoco.Renderer(model, 480, 640)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = robot_bid
        cam.distance, cam.elevation, cam.azimuth = 0.9, -40.0, 135.0
        ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '640x480',
                               '-r', '60', '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', str(video)],
                              stdin=subprocess.PIPE)
        for i, f in enumerate(frames):
            pose(f)
            renderer.update_scene(data, camera=cam)
            trail(renderer.scene, i)
            ff.stdin.write(renderer.render().tobytes())
        ff.stdin.close()
        ff.wait()
        print(f'wrote {video} ({len(frames) / 60:.1f} s)')
        return

    print('Controls: Left-drag = orbit, Right-drag = pan, Scroll = zoom. Plays in real time and loops.')
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = robot_bid
        viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 0.9, -40.0, 135.0
        while viewer.is_running():
            t0 = time.perf_counter()
            for i, f in enumerate(frames):
                if not viewer.is_running():
                    break
                pose(f)
                with viewer.lock():
                    viewer.user_scn.ngeom = 0
                    trail(viewer.user_scn, i)
                viewer.sync()
                rem = f[0] - frames[0][0] - (time.perf_counter() - t0)
                if rem > 0:
                    time.sleep(rem)
            time.sleep(1.5)


# ------------------------------------------------------------------ OUR firmware, live (sim/bin/stm32_sim)
MISSIONS = {'O': 'Trial 1 (Red A -> Red B)', 'o': 'Trial 1 (no layout map)', 'M': 'Trial 2 maze', 'T': 'test drive',
            'F': 'follow the line', 'R': 'safe 180 turn'}


def run_firmware(letter, scene, video=None, seconds=180.0):
    """The REAL STM32 firmware (stm32_sim: the code that gets flashed, on the MuJoCo physics) drives; this shows it.
    The simulator writes every pose at 60 Hz (SIM_PHYS_TRACE); the window plays it as it happens."""
    import socket, tempfile
    model = mujoco.MjModel.from_xml_path(str(XML_PATH))
    data = mujoco.MjData(model)
    robot_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'robot')
    sim_bin = ROOT / 'sim' / 'bin' / 'stm32_sim'
    if not sim_bin.exists():
        raise SystemExit('build it first: xmake build -P sim stm32_sim')
    run_dir = Path(tempfile.mkdtemp(prefix='pb_fw_'))
    trace = run_dir / 'trace.txt'
    # Pick a guaranteed-free UDP port trio so stale runs never block communication!
    port = None
    for _ in range(50):   # port, port + 1 and port + 2 must all be free (control, UART in, UART peer)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('127.0.0.1', 0))
            cand = probe.getsockname()[1]
        if cand + 2 > 65535:
            continue
        socks = []
        try:
            for k in range(3):
                s_ = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); socks.append(s_)
                s_.bind(('127.0.0.1', cand + k))
            port = cand
        except OSError:
            pass
        finally:
            for s_ in socks:
                s_.close()
        if port:
            break
    if port is None:
        raise SystemExit('no free UDP port trio found')
    # SIM_NO_CATCHUP: the simulated STM32's clock never jumps to catch up with wall time, so a busy computer only
    # slows the preview down (it used to make the watchdog fire: "IWDG1 timeout" right after the start)
    # SIM_AUTO_MOT: the simulator starts the mission itself at 3.0 s of STM32 time, after the gyro calibration
    # (a wall-clock wait started it at 0.9 s on a busy computer: uncalibrated gyro, the robot lost its way)
    env = dict(os.environ, SIM_NO_CATCHUP='1', SIM_AUTO_MOT=letter, SIM_AUTO_MOT_MS='3000', SIM_PHYS='1', SIM_PHYS_MODEL=str(XML_PATH), SIM_PHYS_SCENE=scene, SIM_PHYS_TRACE=str(trace),
               SIM_CTRL_PORT=str(port), SIM_UART_PORT=str(port + 1), SIM_UART_PEER=str(port + 2))
    err_path = run_dir / 'stm32.log'
    err_fh = open(err_path, 'w')
    proc = subprocess.Popen([str(sim_bin)], cwd=run_dir, env=env, stdout=subprocess.DEVNULL, stderr=err_fh)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    print(f'Firmware: {MISSIONS.get(letter, letter)} from scene "{scene}" (sim/bin/stm32_sim, the code that gets flashed)', flush=True)
    print('  the mission starts at 3.0 s of STM32 time (after the gyro calibration)...', flush=True)

    last_hello = [0.0]
    last_mot = [0.0]
    last_mis = [None]
    started = [False]
    STATE_NAMES = ({0: 'Idle', 1: 'Plan', 2: 'Turn', 3: 'Drive', 4: 'Done', 5: 'Failed', 6: 'BackOff', 7: 'PanScan', 8: 'Cruise', 9: 'Recover'}
                   if letter in ('O', 'o') else   # trial1.hpp Runner::State
                   {0: 'Idle', 1: 'Enter', 2: 'Settle', 3: 'Align', 4: 'Turn', 5: 'Leg', 6: 'Exit', 7: 'Done', 8: 'Failed', 9: 'Peek', 10: 'Center'}
                   if letter == 'M' else {})       # maze.hpp Runner::State
    fh = [None]
    buf = ['']
    def frames():   # new complete trace lines -> qpos rows (never drops partial lines!)
        if fh[0] is None:
            if not trace.exists():
                return []
            fh[0] = open(trace)
        chunk = fh[0].read()
        if not chunk:
            return []
        buf[0] += chunk
        lines = buf[0].split('\n')
        buf[0] = lines.pop()   # keep any partial trailing line until newline arrives
        out = []
        for line in lines:
            if not line or line.startswith('#'):
                continue
            v = line.split()
            if len(v) == model.nq + 1:
                out.append([float(x) for x in v])
        return out
    t_start = time.time()
    def tick():
        if proc.poll() is not None:
            err_fh.flush()
            err = err_path.read_text(errors='ignore') if err_path.exists() else ''
            print(f'  [error] stm32_sim exited early (code {proc.returncode}): {err[-400:]}', flush=True)
            return seconds + 1.0
        el = time.time() - t_start
        # Keep UDP peer registered (non-blocking) so we never miss 1 Hz status packets
        if el - last_hello[0] > 0.5:
            last_hello[0] = el
            try:
                sock.sendto(b'hello', ('127.0.0.1', port))
            except OSError:
                pass
        # Send mission command after 1.5 s gyro cal, and retry every 1.6 s until state != 0!
        # (the mission command is sent by the simulator itself: SIM_AUTO_MOT; re-sending it restarted a running mission)
        # Non-blocking drain of all status packets from stm32_sim
        while True:
            try:
                pkt, _ = sock.recvfrom(4096)
            except (BlockingIOError, ConnectionRefusedError, OSError):
                break
            if not pkt.startswith(b'{'):
                continue
            try:
                st = json.loads(pkt)
            except ValueError:
                continue
            if 'mis' in st:
                m = st['mis']
                if m[0] != 0:
                    started[0] = True
                if m != last_mis[0]:
                    last_mis[0] = list(m)
                    sname = STATE_NAMES.get(m[0], str(m[0]))
                    print(f'  t {el:5.1f} s  state {m[0]} ({sname})  legs {m[4]}  plans/visited {m[3]}  pose ({m[7]}, {m[8]})', flush=True)
        return el

    rq = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'robot_free')])
    tof_sites = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f'tof{i + 1}') for i in range(8)]
    trail = []
    arena_only = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)

    def overlay(scn):
        # orange: the path driven so far; green / red: the 8 ToF beams to what they hit (red = closer than 150 mm)
        if not trail or np.hypot(*(np.array(data.qpos[rq:rq + 2]) - trail[-1])) > 0.01:
            trail.append(np.array(data.qpos[rq:rq + 2]))
        def seg(a, b, rgba, w):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, dtype=np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, w, np.asarray(a, float), np.asarray(b, float))
            scn.ngeom += 1
        for a, b in zip(trail[::2], trail[2::2]):
            seg([a[0], a[1], 0.004], [b[0], b[1], 0.004], [1.0, 0.55, 0.0, 0.9], 0.003)
        for sid in tof_sites:
            if sid < 0:
                continue
            p = data.site_xpos[sid].copy(); v = data.site_xmat[sid].reshape(3, 3)[:, 0].copy()
            gid = np.zeros(1, dtype=np.int32)
            d = mujoco.mj_ray(model, data, p, v, arena_only, 1, robot_bid, gid)
            d = 2.0 if d < 0 or d > 2.0 else d
            seg(p, p + v * d, [0.9, 0.1, 0.1, 0.8] if d < 0.15 else [0.1, 0.85, 0.2, 0.6], 0.0015)

    try:
        if video:
            renderer = mujoco.Renderer(model, 480, 640)
            cam = mujoco.MjvCamera()
            cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            cam.trackbodyid = robot_bid
            cam.distance, cam.elevation, cam.azimuth = 1.2, -50.0, 135.0
            ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '640x480',
                                   '-r', '60', '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', str(video)], stdin=subprocess.PIPE)
            n = 0
            while tick() < seconds:
                for q in frames():
                    data.qpos[:] = q[1:]
                    mujoco.mj_forward(model, data)
                    renderer.update_scene(data, camera=cam)
                    overlay(renderer.scene)
                    ff.stdin.write(renderer.render().tobytes())
                    n += 1
                time.sleep(0.02)
            ff.stdin.close(); ff.wait()
            print(f'wrote {video} ({n / 60:.0f} s)')
            return
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = robot_bid
            viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 1.2, -50.0, 135.0
            while viewer.is_running() and tick() < seconds:
                fr = frames()
                if fr:
                    data.qpos[:] = fr[-1][1:]
                    mujoco.mj_forward(model, data)
                    viewer.user_scn.ngeom = 0
                    overlay(viewer.user_scn)
                    viewer.sync()
                time.sleep(1.0 / 60.0)
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        for h in (err_fh, fh[0], sock):
            try:
                if h is not None:
                    h.close()
            except OSError:
                pass
        # keep the firmware log of the last run, drop the temporary folder
        keep = ROOT / 'sim' / 'out' / 'preview_last_firmware.log'
        try:
            keep.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(err_path, keep)
            print(f'  firmware log: {keep}')
        except OSError:
            pass
        shutil.rmtree(run_dir, ignore_errors=True)


def replay_trace(trace_path, design=4, start_s=0.0, speed=1.0):
    """Replay any saved regress.py trace.txt in 3D MuJoCo, jumping straight to --from SEC."""
    xml = HERE / f'perabots_d{design}.xml'
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    rq = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'robot_free')])
    rows = []
    with open(trace_path) as fh:
        for line in fh:
            vals = line.split()
            if len(vals) >= model.nq + 1:
                t_val = float(vals[0])
                if t_val >= start_s:
                    rows.append((t_val, np.array([float(v) for v in vals[1:1 + model.nq]])))
    if not rows:
        print(f'[error] no trace frames >= {start_s} s in {trace_path}')
        return
    print(f'Replaying {trace_path} (Design {design}) from t={rows[0][0]:.2f} s to {rows[-1][0]:.2f} s ({len(rows)} frames, {speed:g}x)...')
    data.qpos[:] = rows[0][1]
    mujoco.mj_forward(model, data)
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [data.qpos[rq], data.qpos[rq + 1], 0.08]
        viewer.cam.distance = 0.65
        viewer.cam.elevation = -55.0
        viewer.cam.azimuth = 90.0
        t_wall0, t_sim0 = time.time(), rows[0][0]
        i = 0
        while viewer.is_running() and i < len(rows):
            target_sim = t_sim0 + (time.time() - t_wall0) * speed
            while i + 1 < len(rows) and rows[i + 1][0] <= target_sim:
                i += 1
            data.qpos[:] = rows[i][1]
            mujoco.mj_forward(model, data)
            viewer.cam.lookat[0] = data.qpos[rq]
            viewer.cam.lookat[1] = data.qpos[rq + 1]
            viewer.sync()
            if i == len(rows) - 1:
                time.sleep(0.05)
            else:
                time.sleep(0.015)


def main():
    scenes = json.loads(SCENES_PATH.read_text(encoding='utf-8'))
    ap = argparse.ArgumentParser(description='Run real PeraBots_UC submission algorithms in 3D MuJoCo physics!')
    ap.add_argument('--scene', default='start', choices=list(scenes.keys()),
                    help='Starting scene: start (Trial 1 -> Trial 2), maze (Trial 2), line, piece')
    ap.add_argument('--speed', type=float, default=1.5, help='Playback speed multiplier (default 1.5x)')
    ap.add_argument('--all-16-sensors', action='store_true',
                    help='Enable all 16 Webots beams instead of strict real 8x VL53L0X hardware mode')
    ap.add_argument('--headless-seconds', type=float, default=None,
                    help='Run headlessly for N simulated seconds to verify algorithm completion')
    ap.add_argument('--demo', metavar='NAME', help='record and replay a trained controller: hand_pid, hand_lqr, pid, lqr')
    ap.add_argument('--task', default='grid', choices=list(TASKS), help='--demo task (default grid)')
    ap.add_argument('--seed', type=int, default=1, help='--demo scenario number (each one is a different random world)')
    ap.add_argument('--replay', metavar='JSON', help='replay a run recorded by sim/bin/motion_bench record')
    ap.add_argument('--trace', metavar='TXT', help='replay a saved regress.py trace.txt in 3D MuJoCo')
    ap.add_argument('--from', dest='start_s', type=float, default=0.0, help='with --trace: jump straight to this timestamp (seconds)')
    ap.add_argument('--design', type=int, default=4, help='with --trace: robot design XML (3 or 4, default 4)')
    ap.add_argument('--naive', action='store_true', help='--task turn: spin where it stands (old way) instead of the safe turn')
    ap.add_argument('--video', metavar='MP4', help='with --demo/--replay/--firmware: render to an MP4 instead of a window')
    ap.add_argument('--firmware', metavar='LETTER', help='run OUR firmware (sim/bin/stm32_sim) live: O = Trial 1, M = maze, '
                    'T = test drive, F = line, R = safe turn (the robot starts at --scene)')
    ap.add_argument('--seconds', type=float, default=180.0, help='--firmware: how long to run')
    ap.add_argument('--uc', action='store_true', help='run the OLD PeraBots_UC Python (Webots) controller instead of our firmware')
    args = ap.parse_args()
    if args.trace:
        replay_trace(args.trace, design=args.design, start_s=args.start_s, speed=args.speed)
        return
    if not (args.firmware or args.demo or args.replay or args.uc):
        # default: OUR firmware (the code that gets flashed), the mission that fits the scene
        args.firmware = {'maze': 'M', 'redb': 'M', 'line': 'F', 'piece': 'F'}.get(args.scene, 'O')
        print(f'(no mode given: running OUR firmware, mission {args.firmware}; --uc runs the old Python controller)')
    if args.firmware:
        run_firmware(args.firmware, args.scene, args.video, args.seconds)
        return
    if args.demo or args.replay:
        replay(record_demo(args.demo, args.task, args.seed, args.naive) if args.demo else args.replay, args.video)
        return

    if not SUBMISSION_CTRL.exists():
        raise FileNotFoundError(f'Missing PeraBots_UC submission controller: {SUBMISSION_CTRL}')

    model = mujoco.MjModel.from_xml_path(str(XML_PATH))
    model.opt.timestep = 0.001  # 1 kHz implicitfast physics -> smooth 60 FPS real-time 3D preview!
    data = mujoco.MjData(model)
    rbid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'robot')
    rq = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'robot_free')])
    l_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'wheel_left')
    r_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'wheel_right')
    # Realistic GA12-N20 1:50 gearbox reflected armature so wheel velocity control is 100% chatter-free!
    model.dof_armature[int(model.jnt_dofadr[l_jid])] = 5e-4
    model.dof_armature[int(model.jnt_dofadr[r_jid])] = 5e-4
    if args.scene == 'maze':
        # Spawn at the Red B maze entrance corridor facing +y (90 deg) so detect_start_mode() enters Trial 2 MAZE cleanly!
        sc = {'label': 'Trial 2: maze entrance corridor (Red B -> 9x4 Labyrinth)', 'x': 0.220, 'y': 1.275, 'heading': 90.0}
    else:
        sc = scenes[args.scene]
    set_robot_pose(model, data, rq, sc['x'], sc['y'], sc['heading'])

    ctx = dict(
        model=model, data=data, rbid=rbid, rq=rq,
        l_qpos=int(model.jnt_qposadr[l_jid]), r_qpos=int(model.jnt_qposadr[r_jid]),
        l_dof=int(model.jnt_dofadr[l_jid]),   r_dof=int(model.jnt_dofadr[r_jid]),
        w_cmd=[0.0, 0.0], w_int=[0.0, 0.0], viewer=None, cfg=None, speed=args.speed,
        max_sim_seconds=args.headless_seconds,
        strict_8_tof=(not args.all_16_sensors),
        rng=np.random.default_rng(42),
    )

    # Inject virtual `controller` module so PeraBots_UC/main_controller.py runs unmodified!
    ctrl_mod = types.ModuleType('controller')
    ctrl_mod.Robot = make_mujoco_robot_class(ctx)
    sys.modules['controller'] = ctrl_mod

    spec = importlib.util.spec_from_file_location('perabots_uc_main', str(SUBMISSION_CTRL))
    mc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mc)
    mc.ENABLE_RUN_MONITOR = False
    calibrate_for_mars_rover(mc.RobotConfiguration)
    ctx['cfg'] = mc.RobotConfiguration

    mode_str = 'STRICT REAL 8x VL53L0X (+ black-surface 0.42m cap + 4mm noise)' if ctx['strict_8_tof'] else '16 Webots beams'
    print(f'=== Running REAL PeraBots_UC submission algorithms in MuJoCo 3D ===')
    print(f'  Scene: {args.scene} ({sc["label"]}) | Speed: {args.speed}x | Sensors: {mode_str}')

    if args.headless_seconds is not None:
        mc.main()
        print(f'Headless run finished at t={args.headless_seconds:.1f}s -> pose=({data.qpos[rq]:.3f}, {data.qpos[rq+1]:.3f})')
        return

    with mujoco.viewer.launch_passive(model, data) as viewer:
        ctx['viewer'] = viewer
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = rbid
        viewer.cam.distance = 1.25
        viewer.cam.elevation = -42.0
        viewer.cam.azimuth = 135.0
        mc.main()


if __name__ == '__main__':
    main()
