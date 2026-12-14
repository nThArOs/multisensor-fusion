"""Détecteur YOLOX (ONNX) : même mise à l'échelle et même décodage que attention_node."""
import pathlib
from dataclasses import dataclass

import cv2
import numpy as np

COCO_CLASSES = 80
NMS_IOU = 0.45


@dataclass
class Detection:
    target: str
    score: float
    box: tuple  # (x1, y1, x2, y2) en pixels de l'image


def read_class_names(model_path):
    """Contenu de <modèle>.classes.txt (avec ou sans .onnx dans le nom), ou None."""
    model = pathlib.Path(model_path)
    for path in (model.with_suffix(".classes.txt"), model.with_name(model.name + ".classes.txt")):
        if path.exists():
            lines = path.read_text(encoding="utf-8").splitlines()
            return [line.strip() for line in lines if line.strip()]
    return None


def class_columns(targets, outputs, names):
    """{cible active: colonnes de classes du réseau qui la désignent}."""
    enabled = [t for t in targets.values() if t.enabled]
    if outputs == COCO_CLASSES:
        return {t.name: list(t.coco_classes) for t in enabled if t.coco_classes}
    if names is None and outputs == 1:
        names = ["car"]  # même convention que eval_detector.py
    if names is None or len(names) != outputs:
        raise ValueError(f"modèle à {outputs} classes : il faut un fichier <modèle>.classes.txt "
                         f"de {outputs} lignes (un nom de cible par ligne)")
    return {t.name: [names.index(t.name)] for t in enabled if t.name in names}


def tile_rects(width, height, tiles):
    """L'image entière, ou tiles x tiles morceaux (x, y, l, h) qui se recouvrent de 20 %."""
    if tiles <= 1:
        return [(0, 0, width, height)]
    w, h = int(width / (tiles - 0.2 * (tiles - 1))), int(height / (tiles - 0.2 * (tiles - 1)))
    return [(round(i * (width - w) / (tiles - 1)), round(j * (height - h) / (tiles - 1)), w, h)
            for j in range(tiles) for i in range(tiles)]


def decode(output, size, scale):
    """Sortie YOLOX -> boîtes (x1, y1, x2, y2) en pixels, objectness et scores de classes."""
    rows = output.reshape(-1, output.shape[-1])
    grids, strides = [], []
    for stride in (8, 16, 32):
        n = size // stride
        gy, gx = np.mgrid[0:n, 0:n]
        grids.append(np.stack([gx.ravel(), gy.ravel()], axis=1))
        strides.append(np.full((n * n, 1), stride))
    grid, stride = np.concatenate(grids), np.concatenate(strides)
    if len(grid) != len(rows):
        raise ValueError(f"sortie de {len(rows)} cellules, {len(grid)} attendues pour une entrée "
                         f"de {size} px (paramètre input_size)")
    centre = (rows[:, :2] + grid) * stride / scale
    half = np.exp(rows[:, 2:4]) * stride / scale / 2
    return np.concatenate([centre - half, centre + half], axis=1), rows[:, 4], rows[:, 5:]


class Detector:
    def __init__(self, model_path, targets, input_size=416, tiles=1):
        self.net = cv2.dnn.readNetFromONNX(str(model_path))
        self.targets, self.size, self.tiles = targets, input_size, tiles
        # Une passe à blanc donne le nombre de classes et signale dès le départ un modèle inadapté.
        output, scale = self._forward(np.zeros((input_size, input_size, 3), np.uint8))
        decode(output, input_size, scale)  # input_size incompatible : refusé ici aussi
        self.columns = class_columns(targets, output.shape[-1] - 5, read_class_names(model_path))

    def undetectable(self):
        """Cibles actives que ce modèle ne sait pas voir."""
        return [n for n, t in self.targets.items() if t.enabled and n not in self.columns]

    def _forward(self, image):
        scale = min(self.size / image.shape[0], self.size / image.shape[1])
        small = cv2.resize(image, None, fx=scale, fy=scale)
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        canvas[:small.shape[0], :small.shape[1]] = small
        self.net.setInput(cv2.dnn.blobFromImage(canvas))
        return self.net.forward(), scale

    def detect(self, bgr, min_score=None):
        """min_score remplace le seuil de chaque cible (courbes précision-rappel)."""
        if not self.columns:
            return []
        boxes, scores = {n: [] for n in self.columns}, {n: [] for n in self.columns}
        height, width = bgr.shape[:2]
        for x, y, w, h in tile_rects(width, height, self.tiles):
            output, scale = self._forward(bgr[y:y + h, x:x + w])
            found, objectness, classes = decode(output, self.size, scale)
            per_target = np.stack([objectness * classes[:, c].max(axis=1)
                                   for c in self.columns.values()])
            winner = per_target.argmax(axis=0)  # une cellule ne désigne qu'une cible
            for i, name in enumerate(self.columns):
                floor = self.targets[name].min_score if min_score is None else min_score
                keep = (winner == i) & (per_target[i] >= floor)
                boxes[name].extend(found[keep] + [x, y, x, y])
                scores[name].extend(per_target[i][keep].tolist())

        detections = []
        for name in self.columns:
            if not boxes[name]:
                continue
            rects = [[float(a), float(b), float(c - a), float(d - b)]
                     for a, b, c, d in boxes[name]]
            keep = cv2.dnn.NMSBoxes(rects, scores[name], 0.0, NMS_IOU)
            for i in np.array(keep, dtype=int).reshape(-1):
                x1, y1, x2, y2 = boxes[name][i]
                box = (max(float(x1), 0.0), max(float(y1), 0.0),
                       min(float(x2), float(width)), min(float(y2), float(height)))
                if box[2] > box[0] and box[3] > box[1]:
                    detections.append(Detection(name, float(scores[name][i]), box))
        return detections
