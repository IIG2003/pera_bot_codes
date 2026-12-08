"""Train the touch-risk models on Modal (a big CPU box): EBM (explainable, additive) with and without pairwise
interactions, boosted trees, logistic regression. Scored leave-runs-out (5 folds by run). The additive EBM is also
fitted on everything and exported as lookup tables (bin edges + scores per feature) for the STM32.

  python sim/cloud/modal_train.py sim/out/train/touch.npz      # results -> sim/out/train/touch_models.json
"""
import io
import json
import sys
from pathlib import Path

import modal

app = modal.App('kati-train')
image = modal.Image.debian_slim(python_version='3.12').pip_install('numpy', 'scikit-learn', 'interpret')


@app.function(image=image, cpu=32.0, memory=32768, timeout=3600)
def train(npz: bytes) -> dict:
    import numpy as np
    from sklearn.model_selection import GroupKFold
    from sklearn.metrics import average_precision_score
    from sklearn.linear_model import LogisticRegression
    from sklearn.preprocessing import StandardScaler
    from sklearn.pipeline import make_pipeline
    from sklearn.ensemble import HistGradientBoostingClassifier
    from interpret.glassbox import ExplainableBoostingClassifier
    d = np.load(io.BytesIO(npz))
    X, y, g, feat = d['X'].astype(np.float64), d['y'].astype(int), d['g'], [str(f) for f in d['feat']]
    models = {
        'logistic regression': lambda: make_pipeline(StandardScaler(), LogisticRegression(max_iter=3000, class_weight='balanced')),
        'EBM additive (lookup tables)': lambda: ExplainableBoostingClassifier(feature_names=feat, interactions=0, max_bins=32, n_jobs=-1, random_state=0),
        'EBM + 10 pair terms': lambda: ExplainableBoostingClassifier(feature_names=feat, interactions=10, max_bins=32, n_jobs=-1, random_state=0),
        'boosted trees': lambda: HistGradientBoostingClassifier(max_iter=400, learning_rate=0.06, class_weight='balanced', random_state=0),
    }
    out = {'samples': int(len(y)), 'positives': int(y.sum()), 'runs': int(len(set(g.tolist()))), 'models': {}}
    P = {}
    for name, mk in models.items():
        p = np.zeros(len(y))
        for tr, te in GroupKFold(n_splits=5).split(X, y, g):
            p[te] = mk().fit(X[tr], y[tr]).predict_proba(X[te])[:, 1]
        P[name] = p
        res = {'average_precision': float(average_precision_score(y, p))}
        for fa in (0.01, 0.02, 0.05):
            thr = float(np.quantile(p[y == 0], 1 - fa))
            res[f'caught_at_{int(fa * 100)}pct_false_alarms'] = float((p[y == 1] > thr).mean())
        out['models'][name] = res
    # the deployable one: additive EBM on all data -> per-feature lookup tables + its alarm threshold (2 % false alarms)
    ebm = models['EBM additive (lookup tables)']().fit(X, y)
    tables = []
    for i, name in enumerate(ebm.term_names_):
        k = ebm.term_features_[i][0]
        edges = ebm.bins_[k][0]
        edges = [float(e) for e in edges] if not isinstance(edges, dict) else []
        scores = [float(s) for s in ebm.term_scores_[i][1:-1]]   # drop the missing / unknown bins
        tables.append({'feature': name, 'edges': edges, 'scores': scores, 'importance': float(ebm.term_importances()[i])})
    s_full = ebm.decision_function(X)
    out['ebm_export'] = {'intercept': float(ebm.intercept_[0]), 'tables': tables,
                         'alarm_logit_2pct': float(np.quantile(s_full[y == 0], 0.98)),
                         'alarm_logit_5pct': float(np.quantile(s_full[y == 0], 0.95))}
    return out


@app.local_entrypoint()
def main(path: str = 'sim/out/train/touch.npz', out: str = 'sim/out/train/touch_models.json'):
    res = train.remote(Path(path).read_bytes())
    Path(out).write_text(json.dumps(res, indent=1))
    print(f"{res['runs']} runs, {res['samples']} samples, {res['positives']} before a touch\n")
    for name, r in res['models'].items():
        print(f"{name:30s} avg precision {r['average_precision']:.2f}   caught at 1/2/5 % false alarms: "
              f"{r['caught_at_1pct_false_alarms']:.0%} / {r['caught_at_2pct_false_alarms']:.0%} / {r['caught_at_5pct_false_alarms']:.0%}")
    print('\nEBM terms, most important first:')
    for t in sorted(res['ebm_export']['tables'], key=lambda t: -t['importance'])[:10]:
        print(f"  {t['feature']:18s} {t['importance']:.3f}  ({len(t['scores'])} bins)")
