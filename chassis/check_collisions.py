#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
# ]
# ///
"""Full pairwise 3D collision checker for the robot chassis, claw, and camera.

Checks every part in the assembled robot (static parts, electronics layouts A/B,
camera tilt assembly including internal ESP32-CAM parts & Dupont cables, and the
moving claw/lift mechanism across its full travel).

Run:
    python check_collisions.py
    uv run check_collisions.py
    uv run check_collisions.py --layout A --threshold 0.1
    uv run check_collisions.py --all --fasteners
"""
import argparse
import sys
from pathlib import Path

import numpy as np

# Ensure sibling modules in chassis/ can be imported from any working directory
HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import make_camera as cam
import make_chassis as ch
import make_claw as claw
from layouts import LAYOUTS, layout_parts


# Pairs that intentionally overlap in the simplified CAD geometry (e.g., a pin
# plugged into a connector, a servo horn pressed onto a servo shaft, or a ball
# seated inside a snap-fit socket). Pass --all to include these in the report.
ALLOWED_PAIRS = {
    frozenset(('ESP32-CAM (pins)', 'ESP32-CAM cables')),
    frozenset(('tilt servo horn', 'camera tilt servo (SG90)')),
    frozenset(('caster', 'caster ball')),
}


def is_expected_fastener_mate(fastener_name: str, part_name: str) -> bool:
    """True when a fastener intentionally overlaps its mated part in simplified CAD
    (self-tapping pilot holes or bought PCBs/servos/horns modeled without drilled holes)."""
    if not fastener_name.startswith('fastener ['):
        return False
    # Self-tapping screws into undersized pilot holes
    if fastener_name == 'fastener [deck to base]: M3 x 10 mm screw (self-tapping into the lug)' and part_name == 'base':
        return True
    if fastener_name == 'fastener [camera tilt servo]: M2 x 8 mm self-tapping screw (servo bag)' and part_name in (
        'camera tower', 'camera tilt servo (SG90)'
    ):
        return True
    if fastener_name == 'fastener [lift servo (MG90S)]: M2 x 8 mm self-tapping screw (servo bag)' and part_name in (
        'lift mast L', 'lift servo (MG90S)'
    ):
        return True
    # printed module clamps: screws cut their own thread in the floor's pilot hole
    if fastener_name.startswith('fastener [module clamps]:') and 'self-tapping into the floor' in fastener_name and part_name == 'base':
        return True
    if fastener_name.startswith('fastener [module clamps]:') and 'self-tapping into the deck' in fastener_name and part_name == 'electronics deck':
        return True
    if fastener_name.startswith('fastener [XL4015 mounting]:') and 'self-tapping into the boss' in fastener_name and part_name == 'base':
        return True
    if fastener_name == 'fastener [camera]: M2 x 8 mm self-tapping screw (servo bag)' and part_name == 'camera pocket':
        return True
    if fastener_name == 'fastener [camera]: M2 x 6 mm self-tapping screw (servo bag / horn)' and part_name in (
        'camera pocket', 'tilt servo horn'
    ):
        return True
    return False


def module_root(name: str) -> str:
    """Group sub-parts belonging to the same bought module, e.g. 'ESP32-CAM (pins)' -> 'ESP32-CAM'."""
    if ' (' in name and name.endswith(')'):
        # Preserve distinguishing parentheticals like '(MG90S)' or '(MP1584)' when not a subpart tag
        sub = name.rsplit(' (', 1)[1][:-1]
        if sub in {'pcb', 'camera', 'metal', 'chips', 'headers', 'pins',
                   'pcb_black', 'pcb_blue', 'pcb_red', 'pcb_green',
                   'holder', 'cells', 'cap', 'led_blue', 'led_green'}:
            return name.rsplit(' (', 1)[0]
    return name


def is_allowed(a: str, b: str, include_all: bool = False) -> bool:
    if a == b:
        return True
    if module_root(a) == module_root(b):
        return True
    if include_all:
        return False
    if frozenset((a, b)) in ALLOWED_PAIRS:
        return True
    return is_expected_fastener_mate(a, b) or is_expected_fastener_mate(b, a)


def bbox_overlap(ba: np.ndarray, bb: np.ndarray, eps: float = 1e-6) -> bool:
    return not (np.any(ba[3:] <= bb[:3] + eps) or np.any(bb[3:] <= ba[:3] + eps))


def intersect_info(ma, mb, threshold: float):
    """Return (volume_mm3, bbox) if intersection exceeds threshold, else None."""
    inter = ma ^ mb
    v = inter.volume()
    if v > threshold:
        return v, np.array(inter.bounding_box())
    return None


def fmt_bbox(b: np.ndarray) -> str:
    dx, dy, dz = b[3:] - b[:3]
    return (f'x[{b[0]:.1f}..{b[3]:.1f}] y[{b[1]:.1f}..{b[4]:.1f}] z[{b[2]:.1f}..{b[5]:.1f}] '
            f'({dx:.1f}x{dy:.1f}x{dz:.1f} mm)')


def collect_static(layout: str):
    """All static printed, bought, and layout electronics parts in robot frame."""
    parts = []
    for name, m in ch.printed_parts(layout).items():
        parts.append((name, m))
    parts.append(('lift mast L', claw.make_mast(1)))
    parts.append(('lift mast R', claw.make_mast(-1)))
    spacer = claw.make_spacer()
    for s, dz, lbl in ((1, claw.LINK_H, 'lift spacer L upper'),
                       (-1, claw.LINK_H, 'lift spacer R upper'),
                       (-1, 0.0, 'lift spacer R lower')):
        sp = spacer.rotate([-90 if s > 0 else 90, 0, 0]).translate([claw.PIV_X, s * claw.MAST_Y[1], claw.PIV_Z + dz])
        parts.append((lbl, sp))
    parts.append(('camera tower', cam.make_tower()))
    parts.append(('camera pivot', cam.make_pivot()))
    parts.append(('camera tilt servo (SG90)', cam.tilt_servo()))
    parts.append(('lift servo (MG90S)', claw.lift_servo()))
    parts += list(ch.bought_parts())
    parts += [(n, m) for n, m, _ in layout_parts(layout)]
    return parts


def check_pairs(list_a, list_b=None, threshold=0.5, include_all=False, context=''):
    """Check all pairs within list_a (if list_b is None) or between list_a and list_b."""
    hits = []
    ba = [np.array(m.bounding_box()) for _, m in list_a]
    if list_b is None:
        for i, (na, ma) in enumerate(list_a):
            for j in range(i + 1, len(list_a)):
                nb, mb = list_a[j]
                if is_allowed(na, nb, include_all):
                    continue
                if not bbox_overlap(ba[i], ba[j]):
                    continue
                res = intersect_info(ma, mb, threshold)
                if res is not None:
                    v, bb = res
                    hits.append((context, na, nb, v, bb))
    else:
        bb_list = [np.array(m.bounding_box()) for _, m in list_b]
        for i, (na, ma) in enumerate(list_a):
            for j, (nb, mb) in enumerate(list_b):
                if is_allowed(na, nb, include_all):
                    continue
                if not bbox_overlap(ba[i], bb_list[j]):
                    continue
                res = intersect_info(ma, mb, threshold)
                if res is not None:
                    v, bb = res
                    hits.append((context, na, nb, v, bb))
    return hits


def run_checks(layout: str, threshold: float, step: float, include_all: bool, check_fasteners: bool):
    all_hits = []

    # 1. Static vs static (all printed, bought, servos, electronics)
    static = collect_static(layout)
    all_hits += check_pairs(static, None, threshold, include_all, context=f'layout {layout} static')

    # 2. Camera assembly internal (cradle frame: pocket, cover, horn, ESP32-CAM subparts, cables)
    cam_local = [(n, m) for n, m, _ in cam.tilt_parts()]
    cam_local.append(('ESP32-CAM cables', cam.esp_cables()))
    all_hits += check_pairs(cam_local, None, threshold, include_all, context='camera internal (cradle frame)')

    # 3. Camera assembly vs static across tilt sweep
    cam_worst = {}
    tilts = np.arange(cam.TILT_MIN, cam.TILT_MAX + 0.1, step)
    for t in tilts:
        cam_pose = [(n, cam.pose(m, t)) for n, m in cam_local]
        for _, na, nb, v, bb in check_pairs(cam_pose, static, threshold, include_all, context=''):
            key = (na, nb)
            if key not in cam_worst or v > cam_worst[key][0]:
                cam_worst[key] = (v, t, bb)
    for (na, nb), (v, t, bb) in sorted(cam_worst.items()):
        all_hits.append((f'layout {layout} camera tilt {t:.0f} deg', na, nb, v, bb))

    # 4. Claw internal (carriage, fingers, finger servos, lift links) at open/closed & lift ends
    claw_internal_worst = {}
    for phi_name, phi in (('open', claw.FINGER_OPEN), ('closed', claw.FINGER_CLOSED)):
        for theta in (claw.THETA_D, 0.0, claw.THETA_U):
            mv = claw.moving_scene(theta, phi)
            for _, na, nb, v, bb in check_pairs(mv, None, threshold, include_all, context=''):
                key = (na, nb)
                if key not in claw_internal_worst or v > claw_internal_worst[key][0]:
                    claw_internal_worst[key] = (v, theta, phi_name, bb)
    for (na, nb), (v, th, phi_name, bb) in sorted(claw_internal_worst.items()):
        all_hits.append((f'claw internal (lift {th:+.0f} deg, fingers {phi_name})', na, nb, v, bb))

    # 5. Claw moving vs static + camera swept across full lift & finger travel
    cam_swept_parts = [(f'{n} (swept)', ch.union([cam.pose(m, t) for t in tilts])) for n, m in cam_local]
    env = static + cam_swept_parts
    claw_worst = {}
    for theta in np.arange(claw.THETA_D, claw.THETA_U + 0.1, step):
        for phi_name, phi in (('open', claw.FINGER_OPEN), ('closed', claw.FINGER_CLOSED)):
            mv = claw.moving_scene(theta, phi)
            for _, na, nb, v, bb in check_pairs(mv, env, threshold, include_all, context=''):
                key = (na, nb)
                if key not in claw_worst or v > claw_worst[key][0]:
                    claw_worst[key] = (v, theta, phi_name, bb)
    for (na, nb), (v, th, phi_name, bb) in sorted(claw_worst.items()):
        all_hits.append((f'layout {layout} lift {th:+.0f} deg (fingers {phi_name})', na, nb, v, bb))

    # 6. Optional: fasteners vs all non-threaded parts (useful for spotting protruding screws)
    if check_fasteners:
        from fasteners import Kit
        from make_viewer import chassis_fasteners, carriage_fasteners
        from layouts import layout_fasteners

        kit = Kit()
        chassis_fasteners(kit)
        cam.camera_fasteners(kit)
        layout_fasteners(layout, kit)
        f_static = [(f'fastener [{g}]: {lbl}', m) for g, lbl, m in kit.items]
        all_hits += check_pairs(f_static, static, threshold, include_all, context=f'layout {layout} static fasteners')

        f_cam = [(f'fastener [camera]: {lbl}', m) for lbl, m in cam.tilt_fasteners()]
        all_hits += check_pairs(f_cam, cam_local, threshold, include_all, context='camera fasteners (cradle frame)')
        f_cam_worst = {}
        for t in tilts:
            f_cam_pose = [(n, cam.pose(m, t)) for n, m in f_cam]
            for _, na, nb, v, bb in check_pairs(f_cam_pose, static, threshold, include_all, context=''):
                key = (na, nb)
                if key not in f_cam_worst or v > f_cam_worst[key][0]:
                    f_cam_worst[key] = (v, t, bb)
        for (na, nb), (v, t, bb) in sorted(f_cam_worst.items()):
            all_hits.append((f'layout {layout} camera fasteners tilt {t:.0f} deg', na, nb, v, bb))

        r0 = claw.bar_pos(claw.THETA_D)
        f_claw = [(f'fastener [claw]: {lbl}', claw.at(m, r0)) for lbl, m in carriage_fasteners()]
        mv0 = claw.moving_scene(claw.THETA_D, claw.FINGER_CLOSED)
        all_hits += check_pairs(f_claw, mv0, threshold, include_all, context='claw fasteners (lowered)')

    return all_hits


def main():
    ap = argparse.ArgumentParser(description='Check 3D collisions between all robot parts.')
    ap.add_argument('--layout', choices=sorted(LAYOUTS), help='Check only one electronics layout (default: all)')
    ap.add_argument('--threshold', type=float, default=0.5, help='Minimum overlap volume in mm^3 to report (default: 0.5)')
    ap.add_argument('--step', type=float, default=5.0, help='Angle sweep step in degrees (default: 5.0)')
    ap.add_argument('--all', action='store_true', help='Also report normally allowed/mating overlaps')
    ap.add_argument('--fasteners', action='store_true', help='Also check screws/nuts/standoffs against solid parts')
    args = ap.parse_args()

    layouts = [args.layout] if args.layout else sorted(LAYOUTS)
    total = 0
    seen_shared = set()

    for L in layouts:
        print(f'=== Collision check: layout {L} (threshold > {args.threshold:g} mm^3, step {args.step:g} deg) ===')
        hits = run_checks(L, args.threshold, args.step, args.all, args.fasteners)
        # Deduplicate layout-independent hits only in the final count, still print clearly per layout
        if not hits:
            print('  OK - no collisions found.')
        else:
            for ctx, na, nb, v, bb in hits:
                print(f'  [COLLISION] {na}  <->  {nb}')
                print(f'              volume: {v:.2f} mm^3 | where: {ctx}')
                print(f'              bbox:   {fmt_bbox(bb)}')
                sig = (ctx.replace(f'layout {L} ', ''), na, nb)
                if sig not in seen_shared:
                    seen_shared.add(sig)
                    total += 1
        print()

    if total == 0:
        print('SUMMARY: ALL CLEAR (0 collisions).')
        return 0
    print(f'SUMMARY: {total} collision(s) detected.')
    return 1


if __name__ == '__main__':
    sys.exit(main())
