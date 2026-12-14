"""Mémoire de la plateforme : alertes reçues, décisions humaines, retours, état des drones.

Une alerte est identifiée par (drone_id, uuid) ; la plateforme lui donne en plus un numéro. Elle
est « pending » puis « confirmed » ou « rejected » par un humain ; une alerte décidée ne bouge
plus, quoi que le drone renvoie.
"""
import json
import pathlib
import threading
import time

from perception_alerts.contract import DECISIONS
from perception_alerts.fileio import write_atomic

MAX_DRONES = 100
UPDATED = ("class_id", "score", "sightings", "position", "position_source", "stamp", "box")


class Store:
    """Partagé entre les fils du serveur web, d'où le verrou."""

    def __init__(self, directory, offline_after_s=5.0):
        self.directory = pathlib.Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.offline_after_s = offline_after_s
        self._lock = threading.Lock()
        self._alerts, self._drones = [], {}
        path = self.directory / "alerts.json"
        if path.exists():
            self._alerts = json.loads(path.read_text(encoding="utf-8"))["alerts"]
        for alert in self._alerts:  # fichier d'avant la séparation drone / plateforme
            alert.setdefault("drone_id", "inconnu")
            alert.setdefault("uuid", f"ancien-{alert['id']}")
            alert.setdefault("position_source", "pose")

    def image_path(self, alert_id):
        return self.directory / "crops" / f"{alert_id}.jpg"

    def frame_path(self, alert_id):
        return self.directory / "frames" / f"{alert_id}.jpg"

    @staticmethod
    def _public(alert):
        position = alert["position"]
        return dict(alert, position=None if position is None else dict(zip("xyz", position)))

    def alerts(self):
        with self._lock:
            return [self._public(a) for a in self._alerts]

    def _save(self):
        write_atomic(self.directory / "alerts.json",
                     json.dumps({"alerts": self._alerts}, indent=1).encode("utf-8"))

    def upsert(self, message):
        """Crée ou met à jour une alerte (message vérifié par contract.parse_alert). Idempotent."""
        with self._lock:
            key = (message["drone_id"], message["uuid"])
            alert = next((a for a in self._alerts if (a["drone_id"], a["uuid"]) == key), None)
            # Décidée : figée. Moins d'observations : un envoi en retard, plus vieux.
            if alert is not None and (alert["status"] in DECISIONS
                                      or message["sightings"] < alert["sightings"]):
                return self._public(alert)
            new = alert is None
            if new:
                alert = {"id": max((a["id"] for a in self._alerts), default=0) + 1,
                         "drone_id": key[0], "uuid": key[1], "target": message["target"],
                         "status": "pending", "image_version": 0, "received_at": time.time()}
            image = self.image_path(alert["id"])
            if new or not image.is_file() or image.read_bytes() != message["crop"]:
                write_atomic(image, message["crop"])
                alert["image_version"] += 1
            if message["frame"]:
                write_atomic(self.frame_path(alert["id"]), message["frame"])
            elif new:  # un ancien fichier du même numéro ne doit pas reparaître
                self.frame_path(alert["id"]).unlink(missing_ok=True)
            alert.update({k: message[k] for k in UPDATED})
            if new:
                self._alerts.append(alert)
            self._save()
            return self._public(alert)

    def decide(self, alert_id, decision):
        """Décision humaine. KeyError si l'alerte n'existe pas, ValueError si déjà décidée."""
        if decision not in DECISIONS:
            raise ValueError(f"décision inconnue : {decision!r}")
        with self._lock:
            alert = next((a for a in self._alerts if a["id"] == alert_id), None)
            if alert is None:
                raise KeyError(alert_id)
            if alert["status"] != "pending":
                raise ValueError("alerte déjà décidée")
            self._save_feedback(alert, decision)
            alert["status"], alert["decided_at"] = decision, time.time()
            try:
                self._save()
            except OSError:
                alert["status"] = "pending"  # l'opérateur voit l'erreur et pourra recommencer
                del alert["decided_at"]
                raise
            return self._public(alert)

    def _save_feedback(self, alert, decision):
        """Vignette et annotation YOLO pour un futur réentraînement."""
        label = ""  # rejet : image sans objet, un contre-exemple
        if decision == "confirmed":
            if alert.get("class_id") is None:
                return  # sans numéro de classe, une annotation vide serait un faux contre-exemple
            box = " ".join(f"{v:.6f}" for v in alert["box"])
            label = f"{alert['class_id']} {box}\n"
        folder = self.directory / "feedback" / decision / alert["target"]
        # La date évite d'écraser un ancien retour si alerts.json a été effacé.
        stem = f"{int(time.time())}_{alert['id']}"
        write_atomic(folder / f"{stem}.jpg", self.image_path(alert["id"]).read_bytes())
        write_atomic(folder / f"{stem}.txt", label.encode("utf-8"))

    def report(self, status):
        """Battement de coeur vérifié par contract.parse_status."""
        with self._lock:
            drone_id = status["drone_id"]
            if drone_id not in self._drones and len(self._drones) >= MAX_DRONES:
                del self._drones[min(self._drones, key=lambda d: self._drones[d][0])]
            self._drones[drone_id] = (time.monotonic(), status)

    def drones(self):
        """Dernier état de chaque drone ; online False s'il ne donne plus de nouvelles."""
        now = time.monotonic()
        with self._lock:
            return [dict(status, age_s=round(now - seen, 1),
                         online=now - seen <= self.offline_after_s)
                    for _, (seen, status) in sorted(self._drones.items())]
