"""Regroupement des observations à bord du drone : une cible donne une seule alerte.

Avec une position, une observation rejoint l'alerte de même cible la plus proche
(merge_radius_m). Sans position (pose absente ou périmée), rien ne permet de reconnaître deux
objets : toutes les observations d'une même cible forment un seul « épisode », qui dure tant que
la cible est revue avant unlocated_window_s. Il y a donc au plus une alerte « position inconnue »
par cible et par épisode, même si plusieurs objets sont visibles.

La mémoire est bornée (MAX_CANDIDATES, MAX_IMAGES).

Une alerte est levée après min_sightings images distinctes. Ses mises à jour sont envoyées au plus
toutes les resend_s. La mémoire des alertes levées est écrite sur disque (sans les images) pour ne
pas les relever après un redémarrage.
"""
import json
import math
import pathlib
import uuid
from dataclasses import dataclass

import cv2
import numpy as np

from perception_alerts.contract import MAX_IMAGE
from perception_alerts.fileio import write_atomic

MAX_CANDIDATES = 200  # fausses détections isolées : chacune garde ses images
MAX_IMAGES = 100      # alertes levées dont les images restent en mémoire
SAVED = ("uuid", "target", "score", "sightings", "position", "stamp", "box", "last_seen")


@dataclass
class Sighting:
    target: str
    score: float
    position: tuple   # (x, y, z) dans le monde, m ; None si inconnue
    crop: np.ndarray  # vignette BGR
    box: tuple        # boîte dans la vignette, normalisée (cx, cy, l, h)
    frame: bytes = None  # image complète en JPEG, la cible encadrée


def crop_around(image, box, margin=0.5):
    """Vignette avec du contexte autour de la boîte, et la boîte dans son repère."""
    x1, y1, x2, y2 = box
    mx, my = margin * (x2 - x1), margin * (y2 - y1)
    left, top = max(int(x1 - mx), 0), max(int(y1 - my), 0)
    right = min(int(math.ceil(x2 + mx)), image.shape[1])
    bottom = min(int(math.ceil(y2 + my)), image.shape[0])
    w, h = right - left, bottom - top
    relative = (((x1 + x2) / 2 - left) / w, ((y1 + y2) / 2 - top) / h, (x2 - x1) / w,
                (y2 - y1) / h)
    return image[top:bottom, left:right].copy(), relative


def encode_jpeg(image, max_side=1920):
    """JPEG sous la limite du contrat : une grande image est réduite."""
    scale = max_side / max(image.shape[:2])
    if scale < 1:
        image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    for quality in (90, 70, 40):
        ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok and len(data) <= MAX_IMAGE:
            return data.tobytes()
    raise ValueError("image impossible à encoder sous la limite de taille")


class Deduplicator:
    def __init__(self, targets, state_path=None, unlocated_window_s=30.0, resend_s=2.0,
                 log=print):
        self.targets, self.log = targets, log
        self.window, self.resend = unlocated_window_s, resend_s
        self.path = None if state_path is None else pathlib.Path(state_path)
        self.alerts, self.candidates = [], []
        if self.path is not None and self.path.exists():
            try:
                saved = json.loads(self.path.read_text(encoding="utf-8"))["alerts"]
                # Une cible retirée de targets.yaml n'est plus suivie.
                self.alerts = [dict({k: a[k] for k in SAVED}, crop=None, frame=None, dirty=False,
                                    sent=None) for a in saved if a["target"] in targets]
            except (OSError, ValueError, KeyError, TypeError) as error:
                log(f"Mémoire des alertes illisible, repartie de zéro : {error}")

    def _save(self):
        if self.path is None:
            return
        data = {"alerts": [{k: a[k] for k in SAVED} for a in self.alerts]}
        try:
            write_atomic(self.path, json.dumps(data).encode("utf-8"))
        except OSError as error:
            self.log(f"Mémoire des alertes non écrite : {error}")

    def _find(self, sighting, stamp):
        same = [a for a in self.alerts + self.candidates if a["target"] == sighting.target
                and (a["position"] is None) == (sighting.position is None)]
        if sighting.position is None:
            recent = [a for a in same if abs(stamp - a["last_seen"]) <= self.window]
            return max(recent, key=lambda a: a["last_seen"], default=None)
        radius = self.targets[sighting.target].merge_radius_m
        near = [(math.dist(a["position"][:2], sighting.position[:2]), i, a)
                for i, a in enumerate(same)]
        near = [n for n in near if n[0] <= radius]
        return min(near)[2] if near else None

    def add_frame(self, stamp, sightings):
        """Ajoute les observations d'une image ; renvoie les alertes qui viennent d'être levées."""
        raised, changed = [], False
        # Sans position, un candidat oublié ne doit pas compléter un épisode bien plus tard.
        self.candidates = [c for c in self.candidates
                           if c["position"] is not None
                           or abs(stamp - c["last_seen"]) <= self.window]
        # Meilleur score d'abord : c'est lui qui fournit la vignette.
        for s in sorted(sightings, key=lambda s: -s.score):
            target = self.targets[s.target]
            if not target.alert:
                continue
            alert = self._find(s, stamp)
            if alert is None:
                alert = {"uuid": uuid.uuid4().hex, "target": s.target, "score": 0.0,
                         "position": None if s.position is None
                         else [float(v) for v in s.position],
                         "sightings": 0, "stamp": stamp, "last_seen": stamp, "box": None,
                         "crop": None, "frame": None, "dirty": False, "sent": None}
                self.candidates.append(alert)
            if alert["sightings"] and alert["last_seen"] == stamp:
                continue  # une image ne compte qu'une fois par alerte
            alert["last_seen"] = alert["stamp"] = stamp
            alert["sightings"] += 1
            if s.position is not None:
                alert["position"] = [p + (float(v) - p) / alert["sightings"]
                                     for p, v in zip(alert["position"], s.position)]
            if s.score > alert["score"]:
                alert["score"], alert["box"] = float(s.score), [float(v) for v in s.box]
                alert["crop"], alert["frame"] = encode_jpeg(s.crop), s.frame
            candidate = any(c is alert for c in self.candidates)
            if candidate and alert["sightings"] >= target.min_sightings:
                self.candidates = [c for c in self.candidates if c is not alert]
                self.alerts.append(alert)
                raised.append(alert)
                candidate = False
            if not candidate:
                alert["dirty"] = changed = True
        if changed:
            self._save()
        self._trim()
        return [dict(a) for a in raised]

    def _trim(self):
        """Borne la mémoire : seuls les plus récemment vus gardent leurs images."""
        recent = lambda a: -a["last_seen"]
        if len(self.candidates) > MAX_CANDIDATES:
            self.candidates = sorted(self.candidates, key=recent)[:MAX_CANDIDATES]
        held = [a for a in self.alerts if a["crop"] is not None]
        if len(held) > MAX_IMAGES:
            for alert in sorted(held, key=recent)[MAX_IMAGES:]:
                if not alert["dirty"]:
                    alert["crop"] = alert["frame"] = None

    def retry(self, alert_uuid):
        """L'envoi n'a pas pu être écrit : l'alerte redevient à envoyer."""
        for alert in self.alerts:
            if alert["uuid"] == alert_uuid:
                alert["dirty"] = True

    def due(self, now):
        """Alertes à envoyer maintenant : les nouvelles tout de suite, les mises à jour espacées.

        Une alerte relue après un redémarrage n'a plus d'image : elle n'est renvoyée qu'après une
        meilleure observation.
        """
        ready = [a for a in self.alerts if a["dirty"] and a["crop"] is not None
                 and (a["sent"] is None or now - a["sent"] >= self.resend)]
        for alert in ready:
            alert["dirty"], alert["sent"] = False, now
        return [dict(a) for a in ready]
