#!/usr/bin/env python3
"""Train KATI's TinyML Vision Colour Classifier (9 -> 16 -> 5 MLP, 229 weights, < 1 KB Flash)
and export a zero-dependency C++ header: esp32cam/src/vision_mlp.hpp.

Usage:
  # Default (pre-trained on realistic OV3660 glare/shadow/green-cast augmented arena colors):
  uv run --with numpy --with pillow --python 3.12 python tools/tinyml/train_vision_mlp.py

  # At the competition venue (retrains in ~3 seconds on real ESP32-CAM photos!):
  # Put JPEGs/PNGs into tools/tinyml/venue_photos/{floor,blue,green,red,yellow}/
  uv run --with numpy --with pillow --python 3.12 python tools/tinyml/train_vision_mlp.py --photos tools/tinyml/venue_photos
"""
import argparse
from pathlib import Path
import numpy as np

CLASSES = ['Floor', 'Blue', 'Green', 'Red', 'Yellow']
ROOT = Path(__file__).resolve().parents[2]
OUT_HPP = ROOT / 'esp32cam' / 'src' / 'vision_mlp.hpp'


def rgb_to_features(rgb: np.ndarray) -> np.ndarray:
    """rgb: (N, 3) float in [0, 255] -> (N, 9): [R, G, B, sin H, cos H, S, V, R/G, B/G] normalized."""
    r = rgb[:, 0] / 255.0
    g = rgb[:, 1] / 255.0
    b = rgb[:, 2] / 255.0
    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    df = mx - mn
    h = np.zeros_like(mx)
    m = df > 1e-5
    mr = m & (mx == r)
    mg = m & (mx == g) & (~mr)
    mb = m & (~mr) & (~mg)
    h[mr] = ((g[mr] - b[mr]) / df[mr]) % 6.0
    h[mg] = ((b[mg] - r[mg]) / df[mg]) + 2.0
    h[mb] = ((r[mb] - g[mb]) / df[mb]) + 4.0
    h = h / 6.0                                           # [0, 1]
    s = np.where(mx > 1e-5, df / (mx + 1e-6), 0.0)        # [0, 1]
    v = mx                                                # [0, 1]
    rg = np.clip(r / (g + 0.08), 0.0, 3.0) / 3.0          # [0, 1]
    bg = np.clip(b / (g + 0.08), 0.0, 3.0) / 3.0          # [0, 1]
    # hue is an ANGLE: red sits at both 0 and 1. As a plain number 0.99 and 0.01 look maximally far apart; the
    # sinusoidal (Fourier / positional) encoding puts them next to each other (Tancik et al. 2020)
    hs = np.sin(2.0 * np.pi * h); hc = np.cos(2.0 * np.pi * h)
    return np.stack([r, g, b, hs, hc, s, v, rg, bg], axis=1).astype(np.float32)


def make_synthetic_dataset(n_per_class: int = 1200, seed: int = 42):
    """Realistic OV3660 arena colours with exposure, shadow, specular glare & green-cast augmentation."""
    rng = np.random.default_rng(seed)
    xs, ys = [], []

    def augment(base_rgb, n):
        base = np.asarray(base_rgb, dtype=np.float32)
        idx = rng.integers(0, len(base), size=n)
        c = base[idx].copy()
        # Brightness / shadow / glare variation
        gain = rng.uniform(0.45, 1.35, size=(n, 1))
        c = c * gain
        # OV3660 subtle green-cast & warm/cool lighting shift
        wb = rng.uniform([0.88, 0.96, 0.86], [1.10, 1.16, 1.10], size=(n, 3))
        c = c * wb
        # Specular glare (white washout on shiny arena tape/tiles)
        glare = rng.uniform(0.0, 0.22, size=(n, 1)) * (rng.random((n, 1)) < 0.35)
        c = c * (1.0 - glare) + 255.0 * glare
        # Sensor noise
        c += rng.normal(0.0, 7.0, size=(n, 3))
        return np.clip(c, 0.0, 255.0)

    # 0: Floor (matte black arena, white wall/grid lines, neutral grey shadows)
    floor_proto = [
        [18, 18, 20], [32, 34, 36], [52, 55, 58], [80, 82, 84],
        [150, 152, 150], [210, 212, 210], [240, 240, 240],
        [45, 52, 46], [90, 96, 92],  # slightly green-tinted grey floor under OV3660
    ]
    # 1: Blue (maze blue tile + Trial 3 blue piece)
    blue_proto = [
        [20, 55, 195], [30, 80, 225], [15, 45, 165], [45, 105, 235], [25, 95, 190],
    ]
    # 2: Green (maze green tile + Trial 3 green piece)
    green_proto = [
        [22, 155, 45], [35, 190, 60], [18, 125, 38], [55, 205, 75], [30, 165, 80],
    ]
    # 3: Red (Red A / Red B start/finish pads + red piece)
    red_proto = [
        [195, 28, 28], [225, 45, 40], [165, 22, 25], [210, 58, 35],
    ]
    # 4: Yellow (yellow board / highlight / piece)
    yellow_proto = [
        [220, 195, 28], [235, 215, 45], [185, 160, 22], [240, 185, 35],
    ]

    for cls_id, proto in enumerate([floor_proto, blue_proto, green_proto, red_proto, yellow_proto]):
        xs.append(rgb_to_features(augment(proto, n_per_class)))
        ys.append(np.full(n_per_class, cls_id, dtype=np.int64))

    X = np.concatenate(xs, axis=0)
    y = np.concatenate(ys, axis=0)
    perm = rng.permutation(len(y))
    return X[perm], y[perm]


def load_venue_photos(photo_dir: Path, samples_per_img: int = 250):
    from PIL import Image
    rng = np.random.default_rng(7)
    xs, ys = [], []
    for cls_id, name in enumerate(CLASSES):
        sub = photo_dir / name.lower()
        if not sub.exists():
            continue
        for p in sorted(sub.glob('*')):
            if p.suffix.lower() not in ('.jpg', '.jpeg', '.png', '.bmp'):
                continue
            arr = np.asarray(Image.open(p).convert('RGB'), dtype=np.float32)
            # Sample center 50% crop (where the target tile/piece sits)
            h, w, _ = arr.shape
            crop = arr[h // 4 : 3 * h // 4, w // 4 : 3 * w // 4].reshape(-1, 3)
            idx = rng.integers(0, len(crop), size=min(samples_per_img, len(crop)))
            xs.append(rgb_to_features(crop[idx]))
            ys.append(np.full(len(idx), cls_id, dtype=np.int64))
    if not xs:
        return None, None
    return np.concatenate(xs, axis=0), np.concatenate(ys, axis=0)


def train_mlp(X, y, hidden=16, epochs=220, lr=0.025, seed=42):
    rng = np.random.default_rng(seed)
    n, d = X.shape
    c = len(CLASSES)
    split = int(0.85 * n)
    Xtr, ytr = X[:split], y[:split]
    Xva, yva = X[split:], y[split:]

    W1 = (rng.standard_normal((d, hidden)) * np.sqrt(2.0 / d)).astype(np.float32)
    b1 = np.zeros(hidden, dtype=np.float32)
    W2 = (rng.standard_normal((hidden, c)) * np.sqrt(2.0 / hidden)).astype(np.float32)
    b2 = np.zeros(c, dtype=np.float32)

    params = [W1, b1, W2, b2]
    m_opt = [np.zeros_like(p) for p in params]
    v_opt = [np.zeros_like(p) for p in params]
    beta1, beta2, eps = 0.9, 0.999, 1e-8

    for ep in range(1, epochs + 1):
        # Forward
        z1 = Xtr @ W1 + b1
        a1 = np.maximum(0.0, z1)
        logits = a1 @ W2 + b2
        logits -= logits.max(axis=1, keepdims=True)
        ex = np.exp(logits)
        probs = ex / ex.sum(axis=1, keepdims=True)

        # Backprop (cross-entropy + tiny L2)
        dz2 = probs
        dz2[np.arange(len(ytr)), ytr] -= 1.0
        dz2 /= len(ytr)
        dW2 = a1.T @ dz2 + 1e-4 * W2
        db2 = dz2.sum(axis=0)
        da1 = dz2 @ W2.T
        dz1 = da1 * (z1 > 0.0)
        dW1 = Xtr.T @ dz1 + 1e-4 * W1
        db1 = dz1.sum(axis=0)

        grads = [dW1, db1, dW2, db2]
        for i, (p, g) in enumerate(zip(params, grads)):
            m_opt[i] = beta1 * m_opt[i] + (1.0 - beta1) * g
            v_opt[i] = beta2 * v_opt[i] + (1.0 - beta2) * (g * g)
            mh = m_opt[i] / (1.0 - beta1 ** ep)
            vh = v_opt[i] / (1.0 - beta2 ** ep)
            p -= lr * mh / (np.sqrt(vh) + eps)

    # Validation accuracy
    a1 = np.maximum(0.0, Xva @ W1 + b1)
    pred = (a1 @ W2 + b2).argmax(axis=1)
    acc = float((pred == yva).mean()) * 100.0
    print(f'Vision TinyML (9 -> {hidden} -> {c}, {W1.size+b1.size+W2.size+b2.size} weights): val_acc = {acc:.2f}%')
    for ci, cname in enumerate(CLASSES):
        mask = yva == ci
        if mask.any():
            print(f'  {cname:8s}: {(pred[mask] == ci).mean()*100:5.1f}% ({int(mask.sum())} samples)')
    return W1, b1, W2, b2, acc


def fmt_arr(a: np.ndarray) -> str:
    return ', '.join(f'{float(v):.5f}f' for v in a.ravel())


def export_hpp(W1, b1, W2, b2, acc: float, src_note: str):
    H = W1.shape[1]
    C = W2.shape[1]
    code = f"""// Auto-generated by tools/tinyml/train_vision_mlp.py ({src_note}, val_acc={acc:.2f}%)
// KATI TinyML Vision Colour Classifier: 9 -> {H} -> {C} MLP ({W1.size + b1.size + W2.size + b2.size} weights, < 1 KB Flash, < 20 us).
// Zero external dependencies; runs on both ESP32-CAM and macOS cam_sim.
#pragma once
#include <cmath>
#include <cstdint>

namespace vision_ml {{

enum class ColorClass : uint8_t {{
    Floor  = 0,
    Blue   = 1,
    Green  = 2,
    Red    = 3,
    Yellow = 4,
}};

struct Pred {{
    ColorClass cls = ColorClass::Floor;
    float conf = 0.0f;       // softmax confidence [0, 1]
    float probs[5] = {{}};
}};

inline constexpr int kIn = 9, kHid = {H}, kOut = {C};

// W1[kIn][kHid], b1[kHid], W2[kHid][kOut], b2[kOut]
inline constexpr float kW1[{W1.size}] = {{{fmt_arr(W1)}}};
inline constexpr float kB1[{b1.size}] = {{{fmt_arr(b1)}}};
inline constexpr float kW2[{W2.size}] = {{{fmt_arr(W2)}}};
inline constexpr float kB2[{b2.size}] = {{{fmt_arr(b2)}}};

inline Pred classify_rgb(uint8_t R, uint8_t G, uint8_t B) {{
    const float r = static_cast<float>(R) * (1.0f / 255.0f);
    const float g = static_cast<float>(G) * (1.0f / 255.0f);
    const float b = static_cast<float>(B) * (1.0f / 255.0f);
    const float mx = (r > g) ? (r > b ? r : b) : (g > b ? g : b);
    const float mn = (r < g) ? (r < b ? r : b) : (g < b ? g : b);
    const float df = mx - mn;
    float h = 0.0f;
    if (df > 1e-5f) {{
        if (mx == r) {{ h = std::fmod((g - b) / df, 6.0f); if (h < 0.0f) h += 6.0f; }}
        else if (mx == g) {{ h = (b - r) / df + 2.0f; }}
        else {{ h = (r - g) / df + 4.0f; }}
        h *= (1.0f / 6.0f);
    }}
    const float s = (mx > 1e-5f) ? (df / (mx + 1e-6f)) : 0.0f;
    float rg = r / (g + 0.08f); if (rg > 3.0f) rg = 3.0f; rg *= (1.0f / 3.0f);
    float bg = b / (g + 0.08f); if (bg > 3.0f) bg = 3.0f; bg *= (1.0f / 3.0f);
    const float x[kIn] = {{r, g, b, std::sin(6.2831853f * h), std::cos(6.2831853f * h), s, mx, rg, bg}};   // hue as an angle

    float h1[kHid];
    for (int j = 0; j < kHid; ++j) {{
        float acc_v = kB1[j];
        for (int i = 0; i < kIn; ++i) acc_v += x[i] * kW1[i * kHid + j];
        h1[j] = acc_v > 0.0f ? acc_v : 0.0f;
    }}

    float logits[kOut];
    float max_l = -1e9f;
    for (int k = 0; k < kOut; ++k) {{
        float acc_v = kB2[k];
        for (int j = 0; j < kHid; ++j) acc_v += h1[j] * kW2[j * kOut + k];
        logits[k] = acc_v;
        if (acc_v > max_l) max_l = acc_v;
    }}

    Pred p;
    float sum = 0.0f;
    int best = 0;
    for (int k = 0; k < kOut; ++k) {{
        p.probs[k] = std::exp(logits[k] - max_l);
        sum += p.probs[k];
    }}
    for (int k = 0; k < kOut; ++k) {{
        p.probs[k] /= sum;
        if (p.probs[k] > p.probs[best]) best = k;
    }}
    p.cls = static_cast<ColorClass>(best);
    p.conf = p.probs[best];
    return p;
}}

}}  // namespace vision_ml
"""
    OUT_HPP.parent.mkdir(parents=True, exist_ok=True)
    OUT_HPP.write_text(code)
    print(f'Exported {OUT_HPP} ({OUT_HPP.stat().st_size} bytes)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--photos', type=Path, default=None, help='Optional venue_photos/{floor,blue,green,red,yellow}/ folder')
    args = ap.parse_args()

    X, y = make_synthetic_dataset(n_per_class=1200)
    note = 'OV3660 glare/shadow/green-cast synthetic baseline'
    if args.photos and args.photos.exists():
        Xp, yp = load_venue_photos(args.photos)
        if Xp is not None:
            # Blend real venue photos (weighted 3x) with synthetic robustness
            X = np.concatenate([X, Xp, Xp, Xp], axis=0)
            y = np.concatenate([y, yp, yp, yp], axis=0)
            rng = np.random.default_rng(11)
            p = rng.permutation(len(y))
            X, y = X[p], y[p]
            note = f'venue photos ({len(yp)} real samples) + synthetic augmentation'
    W1, b1, W2, b2, acc = train_mlp(X, y)
    export_hpp(W1, b1, W2, b2, acc, note)


if __name__ == '__main__':
    main()
