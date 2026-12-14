#!/usr/bin/env python3
"""Réentraîne YOLOX-nano sur un jeu produit par dataset.sh, sur CPU ou GPU, et l'exporte en ONNX.

Le modèle part des poids COCO. La sortie a une classe par cible (ordre de classes.txt) et le même
format que les ONNX officiels ; un fichier <modèle>.classes.txt l'accompagne pour alert_node et
eval_detector.py. Demande torch, et le dépôt YOLOX 0.3.0 (seuls ses modèles sont utilisés).

Usage : train_yolox.py jeu_train jeu_val --yolox dépôt --weights yolox_nano.pth --out dossier
"""
import argparse
import copy
import math
import pathlib
import random
import sys
import time

import cv2
import numpy as np
import torch

# Classe COCO dont les poids initialisent la sortie d'une cible, quand elle existe.
COCO_INIT = {"car": 2, "person": 0}
PAD = 114
MAX_BOXES = 100


def read_set(root):
    """[(chemin image, boîtes (classe, x1, y1, x2, y2) en pixels de l'image)]."""
    items = []
    for path in sorted((root / "images").glob("*.jpg")):
        rows = [line.split() for line in
                (root / "labels" / f"{path.stem}.txt").read_text().split("\n") if line]
        items.append((path, np.array(rows, np.float32).reshape(-1, 5)))
    return items


class Scenes(torch.utils.data.Dataset):
    """Images augmentées : échelle et recadrage au hasard, mosaïque, miroir, teinte et lumière."""

    def __init__(self, items, size, augment=True):
        self.items, self.size, self.augment = items, size, augment

    def __len__(self):
        return len(self.items)

    def load(self, index):
        path, labels = self.items[index]
        image = cv2.imread(str(path))
        height, width = image.shape[:2]
        boxes = labels.copy()
        boxes[:, 1] = (labels[:, 1] - labels[:, 3] / 2) * width
        boxes[:, 2] = (labels[:, 2] - labels[:, 4] / 2) * height
        boxes[:, 3] = (labels[:, 1] + labels[:, 3] / 2) * width
        boxes[:, 4] = (labels[:, 2] + labels[:, 4] / 2) * height
        return image, boxes

    def place(self, index, side, zoom):
        """Une image mise à l'échelle zoom x (ajustée à side) puis recadrée au hasard dans side."""
        image, boxes = self.load(index)
        scale = side / max(image.shape[:2]) * zoom
        small = cv2.resize(image, None, fx=scale, fy=scale)
        h, w = small.shape[:2]
        # Décalage de l'image dans le carré : négatif quand elle déborde.
        dx = int(random.uniform(min(0, side - w), max(0, side - w)))
        dy = int(random.uniform(min(0, side - h), max(0, side - h)))
        canvas = np.full((side, side, 3), PAD, np.uint8)
        x1, y1 = max(dx, 0), max(dy, 0)
        x2, y2 = min(dx + w, side), min(dy + h, side)
        canvas[y1:y2, x1:x2] = small[y1 - dy:y2 - dy, x1 - dx:x2 - dx]
        boxes[:, 1:] = boxes[:, 1:] * scale + [dx, dy, dx, dy]
        area = (boxes[:, 3] - boxes[:, 1]) * (boxes[:, 4] - boxes[:, 2])
        boxes[:, 1:] = np.clip(boxes[:, 1:], 0, side)
        seen = (boxes[:, 3] - boxes[:, 1]) * (boxes[:, 4] - boxes[:, 2])
        # Une cible presque entièrement coupée n'est plus reconnaissable : on ne l'exige pas.
        return canvas, boxes[(seen > 0.35 * area) & (seen > 16)]

    def __getitem__(self, index):
        size = self.size
        if not self.augment:
            image, boxes = self.load(index)
            scale = size / max(image.shape[:2])
            small = cv2.resize(image, None, fx=scale, fy=scale)
            canvas = np.full((size, size, 3), PAD, np.uint8)
            canvas[:small.shape[0], :small.shape[1]] = small
            boxes[:, 1:] *= scale
        elif random.random() < 0.5:
            half = size // 2
            canvas = np.full((size, size, 3), PAD, np.uint8)
            parts = []
            for k, i in enumerate([index] + random.choices(range(len(self)), k=3)):
                tile, b = self.place(i, half, random.uniform(0.8, 2.0))
                ox, oy = (k % 2) * half, (k // 2) * half
                canvas[oy:oy + half, ox:ox + half] = tile
                b[:, 1:] += [ox, oy, ox, oy]
                parts.append(b)
            boxes = np.concatenate(parts)
        else:
            canvas, boxes = self.place(index, size, random.uniform(0.8, 2.5))

        if self.augment:
            if random.random() < 0.5:
                canvas = canvas[:, ::-1]
                boxes[:, [1, 3]] = size - boxes[:, [3, 1]]
            hsv = cv2.cvtColor(np.ascontiguousarray(canvas), cv2.COLOR_BGR2HSV).astype(np.float32)
            hsv *= [1.0, random.uniform(0.6, 1.4), random.uniform(0.6, 1.4)]
            hsv[..., 0] = (hsv[..., 0] + random.uniform(-6, 6)) % 180
            canvas = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)

        # Format attendu par la tête YOLOX : classe, centre et taille en pixels, lignes vides à 0.
        targets = np.zeros((MAX_BOXES, 5), np.float32)
        for row, (cls, x1, y1, x2, y2) in enumerate(boxes[:MAX_BOXES]):
            targets[row] = cls, (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1
        pixels = torch.from_numpy(np.ascontiguousarray(canvas).transpose(2, 0, 1)).float()
        return pixels, torch.from_numpy(targets)


def build_model(repository, weights, names):
    sys.path.insert(0, str(repository))
    from yolox.models import YOLOPAFPN, YOLOX, YOLOXHead

    backbone = YOLOPAFPN(0.33, 0.25, in_channels=[256, 512, 1024], depthwise=True)
    head = YOLOXHead(len(names), 0.25, in_channels=[256, 512, 1024], depthwise=True)
    model = YOLOX(backbone, head)
    for module in model.modules():
        if isinstance(module, torch.nn.BatchNorm2d):
            module.eps, module.momentum = 1e-3, 0.03
    head.initialize_biases(0.01)
    state = torch.load(weights, map_location="cpu", weights_only=False)["model"]
    own = model.state_dict()
    for key, value in state.items():
        if key in own and own[key].shape == value.shape:
            own[key] = value
        elif "cls_preds" in key:
            for index, name in enumerate(names):
                if name in COCO_INIT:
                    own[key][index] = value[COCO_INIT[name]]
    model.load_state_dict(own)
    return model


def export(model, size, path, names):
    """ONNX au format officiel : sorties non décodées, objet et classes après sigmoïde."""
    model = copy.deepcopy(model).eval()
    model.head.decode_in_inference = False
    torch.onnx.export(model, torch.zeros(1, 3, size, size), str(path), opset_version=11,
                      input_names=["images"], output_names=["output"], dynamo=False)
    path.with_suffix(".classes.txt").write_text("\n".join(names) + "\n")


def validation_loss(model, loader):
    """Perte sur le jeu de validation, sans augmentation (tête en mode entraînement)."""
    was = model.training
    model.train()
    for module in model.modules():
        if isinstance(module, torch.nn.BatchNorm2d):
            module.eval()
    with torch.no_grad():
        losses = [model(images, targets)["total_loss"].item() for images, targets in loader]
    model.train(was)
    return float(np.mean(losses))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("train", type=pathlib.Path)
    parser.add_argument("val", type=pathlib.Path)
    parser.add_argument("--yolox", type=pathlib.Path, required=True)
    parser.add_argument("--weights", type=pathlib.Path, required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--size", type=int, default=416)
    parser.add_argument("--epochs", type=int, default=30)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    cv2.setNumThreads(1)

    names = (args.train / "classes.txt").read_text().split()
    if (args.val / "classes.txt").read_text().split() != names:
        raise SystemExit("les deux jeux doivent avoir les mêmes classes, dans le même ordre")
    device = "cuda" if torch.cuda.is_available() else "cpu"
    args.out.mkdir(parents=True, exist_ok=True)

    def seed_worker(_):
        random.seed(torch.initial_seed() % 2**32)

    loader = torch.utils.data.DataLoader(
        Scenes(read_set(args.train), args.size), batch_size=args.batch, shuffle=True,
        num_workers=args.workers, drop_last=True, worker_init_fn=seed_worker)
    val = torch.utils.data.DataLoader(
        Scenes(read_set(args.val), args.size, augment=False), batch_size=args.batch,
        num_workers=args.workers)
    model = build_model(args.yolox, args.weights, names).to(device)
    average = copy.deepcopy(model)  # moyenne glissante des poids, c'est elle qu'on garde

    decay = [p for p in model.parameters() if p.ndim > 1]
    others = [p for p in model.parameters() if p.ndim <= 1]
    optimizer = torch.optim.AdamW([{"params": decay, "weight_decay": 0.05},
                                   {"params": others, "weight_decay": 0.0}], lr=args.lr)
    steps, warmup = args.epochs * len(loader), len(loader)
    schedule = torch.optim.lr_scheduler.LambdaLR(
        optimizer, lambda s: (s + 1) / warmup if s < warmup else
        0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * (s - warmup) / max(steps - warmup, 1))))

    step, best = 0, float("inf")
    for epoch in range(args.epochs):
        start, total = time.time(), 0.0
        model.train()
        # Les dernières époques se font sans mosaïque ni fort zoom, plus proches du réel.
        if epoch == args.epochs - max(args.epochs // 8, 1):
            model.head.use_l1 = True
        for images, targets in loader:
            loss = model(images.to(device), targets.to(device))["total_loss"]
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 10.0)
            optimizer.step()
            schedule.step()
            step += 1
            keep = min(0.998, step / (step + 10))
            with torch.no_grad():
                for a, b in zip(average.state_dict().values(), model.state_dict().values()):
                    if a.dtype.is_floating_point:
                        a.mul_(keep).add_(b, alpha=1 - keep)
                    else:
                        a.copy_(b)
            total += loss.item()
        score = validation_loss(average, val)
        print(f"époque {epoch + 1}/{args.epochs} : perte {total / len(loader):.3f}, "
              f"validation {score:.3f}, {time.time() - start:.0f} s", flush=True)
        torch.save({"model": average.state_dict()}, args.out / "last.pth")
        if score < best:
            best = score
            torch.save({"model": average.state_dict(), "epoch": epoch + 1}, args.out / "best.pth")
        # Le modèle livré est celui de la meilleure perte de validation, pas forcément le dernier.
        if (epoch + 1) % 5 == 0 or epoch + 1 == args.epochs:
            kept = copy.deepcopy(average)
            saved = torch.load(args.out / "best.pth", map_location=device, weights_only=False)
            kept.load_state_dict(saved["model"])
            for size in (args.size, 640):
                export(kept, size, args.out / f"yolox_nano_sim_{size}.onnx", names)
            print(f"export de l'époque {saved['epoch']}", flush=True)


if __name__ == "__main__":
    main()
