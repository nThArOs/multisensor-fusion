#!/usr/bin/env python3
"""Compare les pistes d'un rejeu (offline_replay) à la vérité terrain, instant par instant.

GOSPA (Rahmathullah et al., 2017), alpha = 2, p = 2, coupure 5 m, en 2D. Les objets réels sont les
cibles et réflecteurs à moins de RANGE_M du porteur **et vus par le lidar** (MIN_POINTS points). Un
objet caché, ou à peine au-delà de la portée, est ignoré : ni manqué s'il n'est pas suivi, ni
fausse piste s'il l'est. Les voitures (target*) et les sphères de calibration (reflector*) sont
notées séparément par report.py. Usage : evaluate.py rejeu.jsonl sortie.json
"""
import json
import sys

import numpy as np

CUTOFF_M, RANGE_M, IGNORE_M, MIN_POINTS = 5.0, 60.0, 5.0, 3


def assign(cost):
    """Affectation de coût minimal ; une paire au-delà de la coupure ne compte pas."""
    n_truth, n_tracks = cost.shape
    limit = CUTOFF_M ** 2
    best = {0: (0.0, [])}  # programmation dynamique sur l'ensemble des objets réels déjà pris
    for j in range(n_tracks):
        for used, (value, pairs) in list(best.items()):
            for i in range(n_truth):
                if used >> i & 1 or cost[i, j] >= limit:
                    continue
                new = value + cost[i, j] - limit
                key = used | 1 << i
                if key not in best or new < best[key][0]:
                    best[key] = (new, pairs + [(i, j)])
    return min(best.values())[1]


def load(path):
    truth, seen, odom, arrays = {}, {}, [], []
    with open(path, encoding="utf-8") as f:
        for line in f:
            kind, value = next(iter(json.loads(line).items()))
            if kind == "truth":
                truth.setdefault(value[0], []).append(value[1:])
            elif kind == "seen":
                seen.setdefault(value[0], []).append(value[1:])
            elif kind == "odom":
                odom.append(value)
            else:
                published, stamp, tracks = value
                arrays.append((published, stamp, np.array(tracks).reshape(len(tracks), 22)))
    truth = {k: np.array(sorted(v)) for k, v in truth.items()}
    seen = {k: np.array(sorted(v)) for k, v in seen.items()}
    return truth, seen, np.array(sorted(odom)), arrays


def match(real, est):
    cost = np.array([[np.sum((p - q) ** 2) for _, q in est] for _, p in real])
    return assign(cost.reshape(len(real), len(est)))


def main():
    truth, seen, odom, arrays = load(sys.argv[1])
    # Grille de temps commune (10 Hz), fixée par la seule vérité terrain du bag : toutes les
    # configurations sont notées sur les mêmes instants et les mêmes objets.
    published = np.array([a[0] for a in arrays])
    first = max(v[0, 0] for v in truth.values()) + 3.0
    end = min(v[-1, 0] for v in truth.values()) - 1.0
    frames = []
    for t in np.arange(np.ceil(first * 10), np.floor(end * 10)) / 10.0:
        ego = np.array([np.interp(t, odom[:, 0], odom[:, i]) for i in (1, 2)])
        real, ignored = [], []
        for k, v in sorted(truth.items()):
            p = np.array([np.interp(t, v[:, 0], v[:, i]) for i in (1, 2)])
            distance = np.linalg.norm(p - ego)
            if distance >= RANGE_M + IGNORE_M:
                continue
            points = seen.get(k)
            visible = points is not None and points[
                max(np.searchsorted(points[:, 0], t + 0.05) - 1, 0), 1] >= MIN_POINTS
            (real if visible and distance < RANGE_M else ignored).append((k, p))
        # Ce qu'un consommateur aurait à l'instant t : la dernière publication, extrapolée depuis
        # l'instant de ses données. Le retard de la chaîne compte donc dans l'erreur.
        i_last = np.searchsorted(published, t, side="right") - 1 if len(published) else -1
        stamp, tracks = arrays[i_last][1:] if i_last >= 0 else (t, [])
        age = t - stamp
        if age >= 0.8:
            tracks = []
        est = []
        for tr in tracks:
            q = np.array((tr[1] + age * tr[3], tr[2] + age * tr[4]))
            if np.linalg.norm(q - ego) < RANGE_M + IGNORE_M:
                est.append((tr, q))
        matched, used = {}, set()
        for i, j in match(real, est):
            tr, q = est[j]
            used.add(j)
            e = real[i][1] - q
            # Covariance propagée au même instant que la position extrapolée.
            pp, pv, vp, vv = (tr[6 + 4 * k:10 + 4 * k].reshape(2, 2) for k in range(4))
            cov = pp + age * (pv + vp) + age ** 2 * vv
            matched[real[i][0]] = {"e2": float(e @ e), "nees": float(e @ np.linalg.solve(cov, e)),
                                   "vehicle": bool(tr[5] > 0.5), "id": int(tr[0])}
        rest = [x for j, x in enumerate(est) if j not in used]
        excused = {j for _, j in match(ignored, rest)}
        false = sum(1 for j, (_, q) in enumerate(rest)
                    if j not in excused and np.linalg.norm(q - ego) < RANGE_M)
        frames.append({"t": int(round(t * 10)), "objects": [k for k, _ in real],
                       "hidden": [k for k, p in ignored if np.linalg.norm(p - ego) < RANGE_M],
                       "matched": matched, "false": false})
    with open(sys.argv[2], "w", encoding="utf-8") as f:
        json.dump(frames, f)


if __name__ == "__main__":
    main()
