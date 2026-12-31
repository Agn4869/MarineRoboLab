"""Reproduce the paired stress tests. Run from the repository root."""
from dataclasses import replace
from itertools import product
from pathlib import Path
import argparse
import json

import numpy as np
from _checkout import activate

activate()
from marinerobolab.tasks.asv.path_following import SeaState, run
from marinerobolab.tasks.asv.path_following.course import MODEL, MiniASV3DOF


def cases():
    # Signed eastward current in m/s, significant wave height in m, drag ratio.
    for east, height, drag in product((0., .18, -.18), (0., .35, .7), (1., .75, 1.25)):
        yield dict(east=east, height=height, drag=drag)


def setup(east, height, drag):
    sea = SeaState(current_m_s=abs(east), current_deg=90 if east >= 0 else 270,
                   hs_m=height, tp_s=5., wave_deg=90)
    coeff = MODEL.coefficients
    plant = MiniASV3DOF(replace(coeff, a_32=coeff.a_32*drag))
    return dict(sea=sea, plant_model=plant)


def cluster(cases):
    """Standardize paired performance features, then use farthest-first K-means."""
    x = np.array([[np.mean(m[k]) for m in c['results'] for k in ('rmse', 'tv')]
                  for c in cases])
    z = (x - x.mean(0)) / np.maximum(x.std(0), 1e-12)
    centers = [z[0]]
    for _ in range(2):
        d = np.min([np.sum((z-c)**2, axis=1) for c in centers], axis=0)
        centers.append(z[d.argmax()])
    centers = np.array(centers)
    for _ in range(100):
        labels = ((z[:, None]-centers)**2).sum(2).argmin(1)
        updated = np.array([z[labels == i].mean(0) for i in range(3)])
        if np.allclose(centers, updated):
            break
        centers = updated
    # Two-dimensional display only. Labels use all features.
    _, singular, vt = np.linalg.svd(z, full_matrices=False)
    for axis in vt[:2]:
        if axis[np.argmax(abs(axis))] < 0:
            axis *= -1
    for case, label, xy in zip(cases, labels, z @ vt[:2].T):
        case.update(group=int(label), xy=xy.round(6).tolist())
    return (singular[:2]**2 / (singular**2).sum()).tolist()


def sweep(output, learn):
    methods = {'PID': {}, 'ADRC': {}}
    if learn:
        from marinerobolab.tasks.asv.path_following.policies import Policy, train
        agent = train('Residual', output)
        methods[Policy] = dict(kind='Residual', agent=agent)
    trials = list(cases())
    seeds = [42, 43, 44]
    for i, case in enumerate(trials):
        kwargs = setup(**case)
        results = []
        for method, params in methods.items():
            rows = [run(method, seed=seed, **kwargs, **params) for seed in seeds]
            # Display one seed at 1 Hz. Metrics use all 900 steps for every seed.
            results.append(dict(method=method if isinstance(method, str) else 'PID + PPO',
                                rmse=[r.rmse for r in rows],
                                tv=[r.metrics['command_variation'] for r in rows],
                                error=[round(p['error_m'], 5) for p in rows[0].rows[9::10]]))
        case['results'] = results
        print(i+1, [round(float(np.mean(m['rmse'])), 4) for m in results], flush=True)
    return dict(seeds=seeds, variance=cluster(trials), cases=trials)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--learn', action='store_true', help='also train a residual PPO once')
    parser.add_argument('--output', type=Path, default=Path('runs/sea'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    data = sweep(args.output, args.learn)
    (args.output/'trials.json').write_text(json.dumps(data, allow_nan=False), encoding='utf8')
