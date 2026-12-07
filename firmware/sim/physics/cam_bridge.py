#!/usr/bin/env python3
"""Camera in the loop: render what the robot's ESP32-CAM sees in the MuJoCo arena and send it to the simulated
ESP32 (sim/bin/cam_sim), which runs the REAL camera code (esp32cam/src/vision_cv.cpp) on it and sends its $PB
packets to the simulated STM32 over the UART - like the real wiring.

  stm32_sim writes every pose to SIM_PHYS_TRACE (60 Hz); this follows that file, puts the model in each pose
  (arm, jaws, camera pan and tilt included: they are joints) and renders 160 x 120 from the lens at 25 frames per
  second of simulated time, RGB565 big-endian (the sensor's DMA format), one UDP datagram per frame.

  python sim/physics/cam_bridge.py --trace run/trace.txt --port 47120 [--model sim/physics/perabots_d4.xml]
  python sim/physics/cam_bridge.py --still --pose 0.22,1.70,90 --png out.png      (one frame, to look at)

The lens: 10.5 mm ahead of the tilt axis along the optical axis (make_camera.py); at the model's reference pose
(tilt 34 deg) the axis points 34 deg down. Horizontal FOV 62 deg (the repo gives 57-66 deg: measure it, plans/
parts_and_parameters.md) -> vertical 48 deg at 4:3. Sensor noise + a little blur so thresholds aren't tuned on
perfectly clean pictures.
"""
import argparse
import math
import os
import socket
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
W, H = 160, 120
HFOV_DEG = 62.0
LENS_MM = 10.5
REF_TILT_DEG = 34.0


def lens_view(model, data):
    """World position and unit optical axis of the lens (from the cam_tilt body)."""
    b = model.body('cam_tilt').id
    R = data.xmat[b].reshape(3, 3)
    t = math.radians(REF_TILT_DEG)
    d_body = np.array([math.cos(t), 0.0, -math.sin(t)])     # optical axis in the body frame at the reference pose
    d = R @ d_body
    p = data.xpos[b] + d * (LENS_MM / 1000.0)
    return p, d / np.linalg.norm(d)


def make_renderer(model):
    model.vis.global_.fovy = 2.0 * math.degrees(math.atan(math.tan(math.radians(HFOV_DEG / 2.0)) * H / W))
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, W)
    model.vis.global_.offheight = max(model.vis.global_.offheight, H)
    r = mujoco.Renderer(model, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    opt.geomgroup[2] = 0          # the camera head itself (the lens sits inside it)
    opt.geomgroup[3] = 0          # collision / mass boxes
    return r, cam, opt


def render(model, data, r, cam, opt, rng):
    p, d = lens_view(model, data)
    L = 1.0
    cam.lookat[:] = p + d * L
    cam.distance = L
    cam.azimuth = math.degrees(math.atan2(d[1], d[0]))
    cam.elevation = math.degrees(math.asin(max(-1.0, min(1.0, d[2]))))
    r.update_scene(data, camera=cam, scene_option=opt)
    img = r.render().astype(np.float32)
    # sensor: a little blur + noise
    img[1:-1, 1:-1] = 0.5 * img[1:-1, 1:-1] + 0.125 * (img[:-2, 1:-1] + img[2:, 1:-1] + img[1:-1, :-2] + img[1:-1, 2:])
    img += rng.normal(0.0, 4.0, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def to_rgb565_be(img):
    r = img[:, :, 0].astype(np.uint16); g = img[:, :, 1].astype(np.uint16); b = img[:, :, 2].astype(np.uint16)
    v = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return v.astype('>u2').tobytes()


def follow(trace, port, model_path, stop_file=None):
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    r, cam, opt = make_renderer(model)
    rng = np.random.default_rng(7)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
    while not Path(trace).exists():
        time.sleep(0.1)
    fh = open(trace)
    buf, last_t, frames = '', -1.0, 0
    while True:
        chunk = fh.read()
        if not chunk:
            if stop_file and Path(stop_file).exists():
                break
            time.sleep(0.01)
            continue
        buf += chunk
        lines = buf.split('\n'); buf = lines.pop()
        latest = None
        for ln in lines:
            if not ln or ln.startswith('#'):
                continue
            v = ln.split()
            if len(v) == model.nq + 1:
                latest = v
        if latest is None:
            continue
        t = float(latest[0])
        if t - last_t < 0.040:          # 25 fps of simulated time
            continue
        last_t = t
        data.qpos[:] = [float(a) for a in latest[1:]]
        mujoco.mj_forward(model, data)
        try:
            sock.sendto(to_rgb565_be(render(model, data, r, cam, opt, rng)), ('127.0.0.1', port))
            frames += 1
        except OSError:
            pass
    print(f'cam_bridge: {frames} frames')


def set_arm(model, data, lift_deg, grip_deg):
    """The arm joints for a servo pose (the same 4-bar maths as sim/stm32shim/phys_mujoco.cpp apply_servos)."""
    th, al = math.radians(lift_deg), math.radians(grip_deg)
    bx, bz = 20.5 + 29.0 * math.cos(th) + 6.5, 82.0 + 29.0 * math.sin(th) - 36.0
    jx, jy = 14.0 + 26.0 * math.cos(al), 10.0 + 26.0 * math.sin(al)
    for name, v in (('arm_lift', th), ('arm_lift2', th), ('hand_x', bx / 1000), ('hand_z', bz / 1000), ('jaw_l_x', jx / 1000),
                    ('jaw_l_y', jy / 1000), ('jaw_r_x', jx / 1000), ('jaw_r_y', -jy / 1000)):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = v


def still(model_path, pose, png, pan=0.0, tilt=34.0):
    from PIL import Image
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    q = model.jnt_qposadr[model.joint('robot_free').id]
    x, y, hd = pose
    data.qpos[q:q + 3] = [x, y, 0.0005]
    data.qpos[q + 3:q + 7] = [math.cos(math.radians(hd) / 2), 0, 0, math.sin(math.radians(hd) / 2)]
    set_arm(model, data, -48.0, 60.0)                 # travel pose: arm down, jaws open (servo.cppm pose_travel)
    data.qpos[model.jnt_qposadr[model.joint('cam_pan').id]] = math.radians(pan)
    data.qpos[model.jnt_qposadr[model.joint('cam_tilt').id]] = math.radians(tilt)
    mujoco.mj_forward(model, data)
    r, cam, opt = make_renderer(model)
    img = render(model, data, r, cam, opt, np.random.default_rng(1))
    Image.fromarray(img).resize((W * 4, H * 4), Image.NEAREST).save(png)
    print('wrote', png)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--trace'); ap.add_argument('--port', type=int, default=47120)
    ap.add_argument('--model', default=str(HERE / 'perabots_d4.xml'))
    ap.add_argument('--stop-file')
    ap.add_argument('--still', action='store_true'); ap.add_argument('--pose', default='0.22,1.70,90')
    ap.add_argument('--pan', type=float, default=0.0); ap.add_argument('--tilt', type=float, default=34.0)
    ap.add_argument('--png', default='cam_still.png')
    a = ap.parse_args()
    if a.still:
        still(a.model, [float(v) for v in a.pose.split(',')], a.png, a.pan, a.tilt)
    else:
        follow(a.trace, a.port, a.model, a.stop_file)
