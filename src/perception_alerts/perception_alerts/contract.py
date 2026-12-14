"""Contrat entre un drone et la plateforme, version 1 (voir PROTOCOLE.md).

Le drone construit les messages, la plateforme les vérifie champ par champ. Sans ROS.
"""
import base64
import binascii
import math
import re

API = "/api/v1"
TOKEN_HEADER = "X-Drone-Token"

MAX_IMAGE = 2 * 1024 * 1024        # octets d'un JPEG décodé
MAX_ALERT_BODY = 6 * 1024 * 1024   # deux images en base64 et les champs
MAX_STATUS_BODY = 4096
MAX_DECISION_BODY = 1024

# Ces identifiants servent aussi de noms de dossiers : pas de séparateur ni de point.
DRONE_ID = re.compile(r"[A-Za-z0-9_-]{1,32}")
NAME = re.compile(r"[A-Za-z0-9_-]{1,64}")
UUID = re.compile(r"[0-9a-f]{32}")

POSITION_SOURCES = ("pose", "none")
HEALTH = ("ok", "stale", "absent")
DETECTOR = ("ok", "absent")
DECISIONS = ("confirmed", "rejected")


def alert_payload(drone_id, record, class_id):
    """Alerte du drone (voir dedup.py) -> message JSON de POST /api/v1/alerts."""
    position = record["position"]
    frame = record["frame"]
    return {
        "drone_id": drone_id,
        "uuid": record["uuid"],
        "target": record["target"],
        "class_id": class_id,
        "score": float(record["score"]),
        "sightings": int(record["sightings"]),
        "position": None if position is None else dict(zip("xyz", map(float, position))),
        "position_source": "none" if position is None else "pose",
        "stamp": float(record["stamp"]),
        "box": [min(max(float(v), 0.0), 1.0) for v in record["box"]],
        "crop": base64.b64encode(record["crop"]).decode("ascii"),
        "frame": base64.b64encode(frame).decode("ascii") if frame else None,
    }


def _require(valid, field, expected):
    if not valid:
        raise ValueError(f"champ '{field}' : {expected}")


def _number(value, field, low, high):
    # La comparaison écarte aussi NaN, les infinis et les entiers démesurés.
    _require(type(value) in (int, float) and low <= value <= high, field,
             f"nombre entre {low:g} et {high:g} attendu")
    _require(math.isfinite(value), field, "nombre fini attendu")
    return float(value)


def _integer(value, field, low, high):
    _require(type(value) is int and low <= value <= high, field,
             f"entier entre {low} et {high} attendu")
    return value


def _text(value, field, pattern):
    _require(isinstance(value, str) and pattern.fullmatch(value) is not None, field,
             f"texte de la forme {pattern.pattern} attendu")
    return value


def _position(value):
    if value is None:
        return None
    _require(isinstance(value, dict) and set(value) == {"x", "y", "z"}, "position",
             "{x, y, z} ou null attendu")
    return [_number(value[axis], f"position.{axis}", -1e7, 1e7) for axis in "xyz"]


def _jpeg(value, field):
    expected = "image JPEG en base64, de taille limitée, attendue"
    _require(isinstance(value, str) and len(value) <= 4 * (MAX_IMAGE + 2) // 3, field, expected)
    try:
        data = base64.b64decode(value, validate=True)
    except (binascii.Error, ValueError):
        data = b""
    _require(data[:3] == b"\xff\xd8\xff" and len(data) <= MAX_IMAGE, field, expected)
    return data


def _fields(message, names):
    if not isinstance(message, dict):
        raise ValueError("un objet JSON est attendu")
    for name in names:
        _require(name in message, name, "manquant")


def parse_alert(message):
    """Message d'alerte vérifié : position en [x, y, z] ou None, images en octets.

    Les champs inconnus sont ignorés : une version 1 plus récente du drone reste acceptée.
    """
    _fields(message, ("drone_id", "uuid", "target", "class_id", "score", "sightings", "position",
                      "position_source", "stamp", "box", "crop", "frame"))
    position = _position(message["position"])
    source = message["position_source"]
    _require(source in POSITION_SOURCES, "position_source", "'pose' ou 'none' attendu")
    _require((position is None) == (source == "none"), "position_source",
             "'none' si et seulement si la position est null")
    box = message["box"]
    _require(isinstance(box, list) and len(box) == 4, "box", "[cx, cy, l, h] attendu")
    class_id = message["class_id"]
    if class_id is not None:
        _integer(class_id, "class_id", 0, 999)
    return {
        "drone_id": _text(message["drone_id"], "drone_id", DRONE_ID),
        "uuid": _text(message["uuid"], "uuid", UUID),
        "target": _text(message["target"], "target", NAME),
        "class_id": class_id,
        "score": _number(message["score"], "score", 0, 1),
        "sightings": _integer(message["sightings"], "sightings", 1, 10 ** 9),
        "position": position,
        "position_source": source,
        "stamp": _number(message["stamp"], "stamp", 0, 1e12),
        "box": [_number(v, "box", 0, 1) for v in box],
        "crop": _jpeg(message["crop"], "crop"),
        "frame": None if message["frame"] is None else _jpeg(message["frame"], "frame"),
    }


def parse_status(message):
    """Battement de coeur vérifié ; position en {x, y, z} ou None."""
    _fields(message, ("drone_id", "position", "yaw", "sensors", "detector", "pending_uploads"))
    position = _position(message["position"])
    yaw = message["yaw"]
    sensors = message["sensors"]
    _require(isinstance(sensors, dict) and len(sensors) <= 16
             and all(NAME.fullmatch(k) and v in HEALTH for k, v in sensors.items()),
             "sensors", "{nom: 'ok', 'stale' ou 'absent'} attendu")
    _require(message["detector"] in DETECTOR, "detector", "'ok' ou 'absent' attendu")
    return {
        "drone_id": _text(message["drone_id"], "drone_id", DRONE_ID),
        "position": None if position is None else dict(zip("xyz", position)),
        "yaw": None if yaw is None else _number(yaw, "yaw", -1e3, 1e3),
        "sensors": dict(sensors),
        "detector": message["detector"],
        "pending_uploads": _integer(message["pending_uploads"], "pending_uploads", 0, 10 ** 9),
    }
