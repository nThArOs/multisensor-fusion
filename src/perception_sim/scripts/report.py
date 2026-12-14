#!/usr/bin/env python3
"""Tableau de synthèse : moyenne et étendue sur les répétitions, voitures et sphères séparées.

"manqués" ne compte que les voitures vues par le lidar ; "cachées" donne la part ignorée.
"signalées" : voitures visibles suivies ET classées véhicule. "chgt id" : changements de piste
associée à une même voiture, sur tout le trajet.
"Erreur communes" ne porte que sur les couples (instant, voiture) suivis par toutes les
configurations qui publient des voitures : en manquer davantage n'embellit donc pas le chiffre.
Usage : report.py dossier_de_résultats
"""
import json
import pathlib
import sys

import numpy as np

CUTOFF2 = 25.0


def load(folder):
    runs = {}
    for path in sorted(pathlib.Path(folder).glob("*.json")):
        runs.setdefault(path.stem.rsplit("_", 1)[0], []).append(json.loads(path.read_text(encoding="utf-8")))
    return runs


def car_keys(run):
    return {(f["t"], k) for f in run for k in f["matched"] if k.startswith("target")}


def metrics(run, common):
    cars = hit = false = 0
    gospa, e2, nees, shared, recall, sphere_as_car = [], [], [], [], [], []
    hidden, flagged, switches, last_id = 0, 0, 0, {}
    for f in run:
        hidden += sum(k.startswith("target") for k in f["hidden"])
        names = [k for k in f["objects"] if k.startswith("target")]
        found = {k: v for k, v in f["matched"].items() if k.startswith("target")}
        cars, hit, false = cars + len(names), hit + len(found), false + f["false"]
        gospa.append(np.sqrt(sum(v["e2"] for v in found.values()) +
                             CUTOFF2 / 2 * (len(names) - len(found) + f["false"])))
        for k, v in found.items():
            e2.append(v["e2"])
            nees.append(v["nees"])
            recall.append(v["vehicle"])
            flagged += v["vehicle"]
            switches += last_id.get(k, v["id"]) != v["id"]
            last_id[k] = v["id"]
            if (f["t"], k) in common:
                shared.append(v["e2"])
        sphere_as_car += [v["vehicle"] for k, v in f["matched"].items() if k.startswith("reflector")]

    def mean(x, scale=1.0):
        return scale * float(np.mean(x)) if x else float("nan")

    return [mean(gospa), 100 * (1 - hit / max(cars, 1)), false / max(len(run), 1),
            np.sqrt(mean(e2)), np.sqrt(mean(shared)), float(np.median(nees)) if nees else float("nan"),
            mean(recall, 100), 100 * flagged / max(cars, 1), mean(sphere_as_car, 100), switches,
            100 * hidden / max(cars + hidden, 1)]


def main():
    runs = load(sys.argv[1])
    windows = {tuple(f["t"] for f in r) for rs in runs.values() for r in rs}
    if len(windows) != 1:
        sys.exit("rejeux notés sur des instants différents : tableau refusé")
    publishing = [car_keys(r) for rs in runs.values() for r in rs if len(car_keys(r)) > 100]
    common = set.intersection(*publishing) if publishing else set()
    columns = ["GOSPA", "manqués%", "fausses", "erreur m", "err.comm.", "NEES", "rappel veh%", "signalées%", "sphère=veh%",
               "chgt id", "cachées%"]
    print(f"couples communs : {len(common)}")
    print(f"{'configuration':<24}" + "".join(f"{c:>13}" for c in columns))
    for name, rs in runs.items():
        table = np.array([metrics(r, common) for r in rs])
        # "err.comm." n'est comparable que pour un rejeu qui couvre tous les couples communs.
        for row, r in zip(table, rs):
            if not common <= car_keys(r):
                row[4] = float("nan")
        cells = []
        for col in table.T:
            if np.isnan(col).all():
                cells.append("-")
            else:
                cells.append(f"{np.nanmean(col):.2f}±{(np.nanmax(col) - np.nanmin(col)) / 2:.2f}")
        print(f"{name:<24}" + "".join(f"{c:>13}" for c in cells) + f"   ({len(rs)} essais)")


if __name__ == "__main__":
    main()
