#!/usr/bin/env python3
"""What is different about the moments just before a wall touch? Mine the simulator logs for rules.

Each [rv] line (10 Hz: the robot's own pose + its 8 ToF readings) is one sample. Label: a [contact] starts within the
next 1.0 s (samples already touching are left out - we want what PRECEDES a touch). Features are things the robot
itself knows at that moment: the 8 distances, where it is in its cell (along / across the heading), how far its heading
is off the grid, how fast it moves and turns, and what it is doing (leg, spin, square-up, dog-leg, recovery).
Then: (1) a shallow decision tree -> readable if/then rules; (2) gradient boosting as the ML upper bound; both scored
leave-runs-out (whole runs held out, never the same run in train and test).

  uv run --with scikit-learn --with numpy python sim/train/touch_rules.py v4M16 v5M16 v3M16 relocM16 ...
"""
import math, re, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
NAMES = ['F', 'FL45', 'FR45', 'FL70', 'FR70', 'L', 'R', 'B']
MOTIONS = ['leg', 'spin', 'square-up', 'dog-leg', 'pull', 'recovery', 'settle', 'other']


def motion_of(line):
    if 'recovery level' in line: return 'recovery'
    if 'dog-leg' in line: return 'dog-leg'
    if 'turn back square' in line or 'square-up' in line: return 'square-up'
    if 'pull' in line: return 'pull'
    if '-> dir' in line:
        rel = int(re.search(r'rel (\d)', line).group(1))
        return 'spin' if rel in (1, 3) else 'leg'
    if 'sense' in line: return None
    return None


def load(run_dir):
    log = (run_dir / 'firmware.log').read_text(errors='replace').splitlines()
    rows, contacts, motion = [], [], 'other'
    for ln in log:
        if ln.startswith('[contact]'):
            m = re.match(r'\[contact\] t ([\d.]+)', ln)
            if m: contacts.append(float(m.group(1)))
        elif ln.startswith('[maze]'):
            mo = motion_of(ln)
            if mo: motion = mo
        elif ln.startswith('[rv] '):
            v = ln.split()
            ms, x, y, th, r, c = int(v[1]), float(v[2]), float(v[3]), float(v[4]), int(v[5]), int(v[6])
            tof = [float(q) for q in v[7:15]]
            rows.append((ms / 1000.0, x, y, th, r, c, tof, motion))
    return rows, np.array(sorted(contacts))


def features(rows, contacts):
    X, y, motions = [], [], []
    prev = None
    for i, (t, x, yy, th, r, c, tof, motion) in enumerate(rows):
        grid = round(th / (math.pi / 2)) * (math.pi / 2)
        herr = th - grid
        ux, uy = math.cos(grid), math.sin(grid)
        dx, dy = x - c * 250.0, yy - r * 250.0
        along, across = dx * ux + dy * uy, -dx * uy + dy * ux
        d = [q if q >= 0 else 600.0 for q in tof]
        d = [min(q, 600.0) for q in d]
        if prev:
            dt = max(t - prev[0], 1e-3)
            v = math.hypot(x - prev[1], yy - prev[2]) / dt
            w = abs(th - prev[3]) / dt
        else:
            v = w = 0.0
        prev = (t, x, yy, th)
        k = np.searchsorted(contacts, t)
        touching_now = k > 0 and t - contacts[k - 1] < 0.55
        if touching_now:
            continue
        label = k < len(contacts) and contacts[k] - t < 1.0
        f = d + [min(d[3], d[5]), min(d[4], d[6]), min(d[0], d[1], d[2]),
                 abs(across), along, abs(herr) * 57.3, v, w * 57.3] + [1.0 if motion == m else 0.0 for m in MOTIONS]
        X.append(f); y.append(1 if label else 0); motions.append(motion)
    return X, y, motions


FEAT = NAMES + ['left_min', 'right_min', 'front_min', 'abs_across', 'along', 'heading_err_deg', 'speed_mm_s',
                'turn_deg_s'] + ['is_' + m for m in MOTIONS]


def main(labels):
    from sklearn.tree import DecisionTreeClassifier, export_text
    from sklearn.ensemble import HistGradientBoostingClassifier
    from sklearn.model_selection import GroupKFold
    from sklearn.metrics import average_precision_score, precision_recall_curve
    X, y, g = [], [], []
    runs = 0
    for lab in labels:
        for dr in sorted((ROOT / 'sim' / 'out' / 'regress' / lab).glob('seed*')):
            if not (dr / 'firmware.log').exists():
                continue
            rows, contacts = load(dr)
            if len(rows) < 50:
                continue
            Xi, yi, _ = features(rows, contacts)
            X += Xi; y += yi; g += [runs] * len(yi); runs += 1
    X, y, g = np.array(X), np.array(y), np.array(g)
    print(f'{runs} runs, {len(y)} samples, {y.sum()} just before a touch ({y.mean():.1%})\n')

    def cv(make):
        p = np.zeros(len(y))
        for tr, te in GroupKFold(n_splits=5).split(X, y, g):
            mdl = make().fit(X[tr], y[tr]); p[te] = mdl.predict_proba(X[te])[:, 1]
        ap = average_precision_score(y, p)
        pr, rc, th = precision_recall_curve(y, p)
        best = max(((2 * a * b / (a + b + 1e-9), a, b) for a, b in zip(pr, rc)), default=(0, 0, 0))
        return ap, best
    tree = lambda: DecisionTreeClassifier(max_depth=4, min_samples_leaf=40, class_weight='balanced', random_state=0)
    gbm = lambda: HistGradientBoostingClassifier(max_iter=300, learning_rate=0.06, class_weight='balanced', random_state=0)
    for name, mk in (('rules (decision tree, depth 4)', tree), ('ML (gradient boosting)', gbm)):
        ap, (f1, p, r) = cv(mk)
        print(f'{name:32s} held-out runs: average precision {ap:.2f} (chance {y.mean():.2f}); best F1 {f1:.2f} at precision {p:.2f} / recall {r:.2f}')
    full = tree().fit(X, y)
    print('\nRULES (whole data set; "class 1" = a touch follows within 1 s):\n')
    print(export_text(full, feature_names=FEAT, show_weights=True))
    g2 = gbm().fit(X, y)
    from sklearn.inspection import permutation_importance
    imp = permutation_importance(g2, X, y, n_repeats=3, random_state=0, scoring='average_precision')
    order = np.argsort(-imp.importances_mean)[:10]
    print('ML: what matters most (drop in average precision when the feature is scrambled):')
    for k in order:
        print(f'  {FEAT[k]:16s} {imp.importances_mean[k]:.3f}')


if __name__ == "__main__" and (len(sys.argv) < 2 or sys.argv[1] not in ("--stack", "--save")):
    main(sys.argv[1:])


def compare_stack(labels):
    """The forecasting-stack idea on touch risk: EBM (explainable additive), boosted trees, logistic regression,
    each scored on held-out runs; then a conformal-style threshold for a chosen false-alarm budget."""
    from sklearn.model_selection import GroupKFold
    from sklearn.metrics import average_precision_score
    from sklearn.linear_model import LogisticRegression
    from sklearn.preprocessing import StandardScaler
    from sklearn.pipeline import make_pipeline
    from sklearn.ensemble import HistGradientBoostingClassifier
    from interpret.glassbox import ExplainableBoostingClassifier
    X, y, g = [], [], []
    runs = 0
    for lab in labels:
        for dr in sorted((ROOT / 'sim' / 'out' / 'regress' / lab).glob('seed*')):
            if not (dr / 'firmware.log').exists():
                continue
            rows, contacts = load(dr)
            if len(rows) < 50:
                continue
            Xi, yi, _ = features(rows, contacts)
            X += Xi; y += yi; g += [runs] * len(yi); runs += 1
    X, y, g = np.array(X), np.array(y), np.array(g)
    models = {
        'logistic regression': lambda: make_pipeline(StandardScaler(), LogisticRegression(max_iter=2000, class_weight='balanced')),
        'EBM (explainable)': lambda: ExplainableBoostingClassifier(feature_names=FEAT, interactions=8, max_bins=64, random_state=0, n_jobs=-1),
        'boosted trees': lambda: HistGradientBoostingClassifier(max_iter=300, learning_rate=0.06, class_weight='balanced', random_state=0),
    }
    P = {}
    for name, mk in models.items():
        p = np.zeros(len(y))
        for tr, te in GroupKFold(n_splits=5).split(X, y, g):
            p[te] = mk().fit(X[tr], y[tr]).predict_proba(X[te])[:, 1]
        P[name] = p
        # conformal-style threshold: the score above which only 2 % of no-touch moments fall (a false-alarm budget)
        thr = np.quantile(p[y == 0], 0.98)
        caught = (p[y == 1] > thr).mean()
        print(f'{name:22s} average precision {average_precision_score(y, p):.2f}   at 2 % false alarms: catches {caught:.0%} of pre-touch moments')
    p = (P['EBM (explainable)'] + P['boosted trees']) / 2
    thr = np.quantile(p[y == 0], 0.98)
    print(f'{"EBM + trees averaged":22s} average precision {average_precision_score(y, p):.2f}   at 2 % false alarms: catches {(p[y == 1] > thr).mean():.0%}')
    ebm = models['EBM (explainable)']().fit(X, y)
    imp = sorted(zip(ebm.term_importances(), ebm.term_names_), reverse=True)[:10]
    print('\nEBM: the terms it adds up, most important first (each is a lookup table on the robot):')
    for v, n in imp:
        print(f'  {n:34s} {v:.3f}')


if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == '--stack':
    compare_stack(sys.argv[2:])


def save_dataset(path, labels):
    """X, y, run ids -> compressed .npz (for training elsewhere, e.g. sim/cloud/modal_train.py)."""
    X, y, g = [], [], []
    runs = 0
    for lab in labels:
        for dr in sorted((ROOT / 'sim' / 'out' / 'regress' / lab).glob('seed*')):
            if not (dr / 'firmware.log').exists():
                continue
            rows, contacts = load(dr)
            if len(rows) < 50:
                continue
            Xi, yi, _ = features(rows, contacts)
            X += Xi; y += yi; g += [runs] * len(yi); runs += 1
    np.savez_compressed(path, X=np.array(X, np.float32), y=np.array(y, np.int8), g=np.array(g, np.int16),
                        feat=np.array(FEAT))
    print(f'{path}: {runs} runs, {len(y)} samples, {int(np.sum(y))} before a touch')


if __name__ == '__main__' and len(sys.argv) > 2 and sys.argv[1] == '--save':
    save_dataset(sys.argv[2], sys.argv[3:])
