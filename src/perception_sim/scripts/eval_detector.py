#!/usr/bin/env python3
"""Précision et rappel par classe d'un détecteur YOLOX (ONNX) sur un jeu produit par dataset.sh.

Détecte avec le code du drone (perception_alerts/detector.py) : les mesures sont celles du
logiciel de vol, seul le seuil de score est abaissé pour tracer les courbes. Les classes du jeu
sont lues dans classes.txt (absent : la seule classe « car ») ; seules les cibles actives de
targets.yaml sont prédites. Les annotations plus petites que --min-px sont ignorées : ni à
trouver, ni comptées comme fausses si on les trouve.

Usage : eval_detector.py jeu modele.onnx [--targets targets.yaml] [--input 416] [--tiles 2]
"""
import argparse
import json
import pathlib
import sys
import time

import cv2
import numpy as np

PACKAGE = pathlib.Path(__file__).resolve().parents[2] / "perception_alerts"
if PACKAGE.is_dir():  # sinon : paquet installé (source install/setup.bash)
    sys.path.insert(0, str(PACKAGE))
from perception_alerts.detector import Detector  # noqa: E402
from perception_alerts.targets import load_targets  # noqa: E402

IOU_MATCH = 0.5
SCORE_FLOOR = 0.01  # bas de la courbe précision-rappel
TARGETS = PACKAGE / "config/targets.yaml"


def iou(a, b):
    """Recouvrement entre la boîte a (x1, y1, x2, y2) et chaque ligne de b."""
    if not len(b):
        return np.zeros(0)
    inter = (np.clip(np.minimum(a[2], b[:, 2]) - np.maximum(a[0], b[:, 0]), 0, None)
             * np.clip(np.minimum(a[3], b[:, 3]) - np.maximum(a[1], b[:, 1]), 0, None))
    area = (a[2] - a[0]) * (a[3] - a[1]) + (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / np.maximum(area - inter, 1e-9)


def match(boxes, scores, truth, wanted):
    """Appariement glouton par score : (score, vrai) des détections comptées, et vérités trouvées."""
    found = np.zeros(len(truth), bool)
    counted = []
    for i in np.argsort(-scores):
        overlap = iou(boxes[i], truth)
        overlap[found] = 0
        best = int(np.argmax(overlap)) if len(overlap) else -1
        if best >= 0 and overlap[best] >= IOU_MATCH:
            found[best] = True
            if wanted[best]:
                counted.append((scores[i], True, best))
        else:
            counted.append((scores[i], False, -1))
    return counted


def average_precision(hits, total):
    """Aire sous la courbe précision-rappel (interpolation sur tous les points)."""
    if not hits or not total:
        return 0.0
    true = np.cumsum([h for _, h in sorted(hits, key=lambda x: -x[0])])
    precision = true / np.arange(1, len(true) + 1)
    precision = np.maximum.accumulate(precision[::-1])[::-1]
    recall = true / total
    return float(np.sum(np.diff(recall, prepend=0.0) * precision))


def report(name, hits, objects, images, flight):
    """Affiche les mesures d'une classe et renvoie son AP."""
    total = len(objects)
    ap = average_precision(hits, total)
    print(f"\n[{name}] {total} à trouver, AP@0.5 : {100 * ap:.1f} %")
    for threshold in sorted({0.25, 0.5, flight}):
        true = sum(h for s, h in hits if s >= threshold)
        false = sum(not h for s, h in hits if s >= threshold)
        label = " (seuil de vol)" if threshold == flight else ""
        print(f"seuil {threshold:.2f}{label} : précision {100 * true / max(true + false, 1):.0f} %, "
              f"rappel {100 * true / max(total, 1):.0f} %, "
              f"fausses par image {false / max(images, 1):.2f}")
    for title, index, edges in (("côté de la boîte (px)", 0, (0, 25, 50, 100, 1e9)),
                                ("distance au centre visé (m)", 1, (0, 20, 30, 45, 1e9))):
        print(f"rappel au seuil 0.25 par {title} :")
        for low, high in zip(edges, edges[1:]):
            found = [o[2] >= 0.25 for o in objects if low <= o[index] < high]
            if found:
                label = f"{low:.0f}-{high:.0f}" if high < 1e9 else f">{low:.0f}"
                print(f"  {label:>8} : {100 * np.mean(found):3.0f} %  (n={len(found)})")
    return ap


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset")
    parser.add_argument("model")
    parser.add_argument("--targets", default=TARGETS)
    parser.add_argument("--input", type=int, default=416)
    parser.add_argument("--tiles", type=int, default=1)
    parser.add_argument("--min-px", type=float, default=12.0)
    args = parser.parse_args()
    root = pathlib.Path(args.dataset)
    listing = root / "classes.txt"
    classes = listing.read_text(encoding="utf-8").split() if listing.exists() else ["car"]
    targets = load_targets(args.targets)
    try:
        detector = Detector(args.model, targets, args.input, args.tiles)
    except ValueError as error:
        raise SystemExit(str(error))
    ranges = {}
    if (root / "meta.jsonl").exists():
        for line in (root / "meta.jsonl").read_text().splitlines():
            record = json.loads(line)
            ranges[record["name"]] = record["range"]

    hits = [[] for _ in classes]
    objects = [[] for _ in classes]  # (taille px, distance, meilleur score trouvé)
    elapsed = []
    images = sorted((root / "images").glob("*.jpg"))
    if not images:
        raise SystemExit(f"aucune image dans {root / 'images'}")
    for path in images:
        image = cv2.imread(str(path))
        height, width = image.shape[:2]
        lines = (root / "labels" / f"{path.stem}.txt").read_text().split("\n")
        rows = np.array([[float(v) for v in l.split()] for l in lines if l]).reshape(-1, 5)
        centre, half = rows[:, 1:3] * [width, height], rows[:, 3:5] * [width, height] / 2
        truth = np.hstack([centre - half, centre + half])
        start = time.perf_counter()
        detections = detector.detect(image, min_score=SCORE_FLOOR)
        elapsed.append(time.perf_counter() - start)
        for k, name in enumerate(classes):
            boxes = np.array([d.box for d in detections if d.target == name]).reshape(-1, 4)
            scores = np.array([d.score for d in detections if d.target == name])
            own = truth[rows[:, 0] == k]
            sizes = np.minimum(own[:, 2] - own[:, 0], own[:, 3] - own[:, 1])
            wanted = sizes >= args.min_px
            best = np.zeros(len(own))
            for score, hit, index in match(boxes, scores, own, wanted):
                hits[k].append((score, hit))
                if hit:
                    best[index] = score
            objects[k] += [(sizes[i], ranges.get(path.stem, 0.0), best[i])
                           for i in range(len(own)) if wanted[i]]

    print(f"{len(images)} images, côté >= {args.min_px:.0f} px, entrée {args.input}, "
          f"tuiles {args.tiles}x{args.tiles}, temps médian : "
          f"{1000 * np.median(elapsed):.0f} ms/image")
    evaluated = []
    for k, name in enumerate(classes):
        if name not in detector.columns:
            print(f"\n[{name}] non prédite par ce modèle ({len(objects[k])} annotations)")
        elif not objects[k]:
            print(f"\n[{name}] aucune annotation à trouver ({len(hits[k])} fausses détections)")
        else:
            evaluated.append(report(name, hits[k], objects[k], len(images),
                                    targets[name].min_score))
    if len(evaluated) > 1:
        print(f"\nmAP@0.5 ({len(evaluated)} classes) : {100 * np.mean(evaluated):.1f} %")


if __name__ == "__main__":
    main()
