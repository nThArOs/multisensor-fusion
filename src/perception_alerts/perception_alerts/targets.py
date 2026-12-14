"""Lecture et validation de targets.yaml, la liste des cibles recherchées."""
import re
from dataclasses import dataclass

import yaml

PLACEMENTS = ("road", "verge", "sidewalk")
# Les noms servent de noms de dossiers : pas de séparateur ni de point.
NAME = re.compile(r"[A-Za-z0-9_-]+")


@dataclass(frozen=True)
class Target:
    name: str
    enabled: bool
    label: int
    alert: bool
    coco_classes: tuple
    min_score: float
    min_sightings: int
    merge_radius_m: float
    center_height_m: float
    sim: dict = None  # utilisé par les scripts de simulation seulement


def _integer(value, low, high=float("inf")):
    return type(value) is int and low <= value <= high


def _number(value):
    return type(value) in (int, float)


RULES = {
    "enabled": (lambda v: type(v) is bool, "true ou false"),
    "label": (lambda v: _integer(v, 1, 255), "un entier de 1 à 255"),
    "alert": (lambda v: type(v) is bool, "true ou false"),
    "coco_classes": (lambda v: isinstance(v, list) and all(_integer(c, 0, 79) for c in v),
                     "une liste d'entiers de 0 à 79"),
    "min_score": (lambda v: _number(v) and 0 < v <= 1, "un nombre dans ]0, 1]"),
    "min_sightings": (lambda v: _integer(v, 1), "un entier >= 1"),
    "merge_radius_m": (lambda v: _number(v) and v > 0, "un nombre > 0"),
    "center_height_m": (lambda v: _number(v) and v >= 0, "un nombre >= 0"),
}
SIM_RULES = {
    "models": (lambda v: isinstance(v, list) and v and all(isinstance(m, str) for m in v),
               "une liste non vide de noms de modèles"),
    "placement": (lambda v: v in PLACEMENTS, "road, verge ou sidewalk"),
    "count": (lambda v: isinstance(v, list) and len(v) == 2 and all(_integer(c, 0) for c in v)
              and v[0] <= v[1], "[min, max] avec 0 <= min <= max"),
    "min_gap_m": (lambda v: _number(v) and v >= 0, "un nombre >= 0"),
}


def _check(where, entry, rules, optional=()):
    if not isinstance(entry, dict):
        raise ValueError(f"{where} : un dictionnaire est attendu")
    unknown = [k for k in entry if k not in rules and k not in optional]
    if unknown:
        raise ValueError(f"{where} : clé inconnue {', '.join(map(repr, unknown))}")
    for key, (valid, expected) in rules.items():
        if key not in entry:
            raise ValueError(f"{where} : clé manquante '{key}'")
        if not valid(entry[key]):
            raise ValueError(f"{where}.{key} : {expected} attendu, reçu {entry[key]!r}")


def parse_targets(data):
    """Dictionnaire YAML -> {nom: Target}, dans l'ordre du fichier. ValueError si invalide."""
    if not isinstance(data, dict) or set(data) != {"targets"} \
            or not isinstance(data["targets"], dict) or not data["targets"]:
        raise ValueError("le fichier doit contenir une unique clé 'targets' non vide")
    targets, labels = {}, {}
    for name, entry in data["targets"].items():
        where = f"targets.{name}"
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError(f"{where} : nom limité aux lettres, chiffres, '_' et '-'")
        _check(where, entry, RULES, optional=("sim",))
        if "sim" in entry:
            _check(f"{where}.sim", entry["sim"], SIM_RULES)
        if entry["label"] in labels:
            raise ValueError(f"{where} : label {entry['label']} déjà pris par "
                             f"'{labels[entry['label']]}'")
        labels[entry["label"]] = name
        targets[name] = Target(name=name, **{**entry,
                                             "coco_classes": tuple(entry["coco_classes"])})
    return targets


def load_targets(path):
    with open(path, encoding="utf-8") as f:
        return parse_targets(yaml.safe_load(f))


def enabled_names(targets):
    """Noms des cibles actives, dans l'ordre du fichier : l'ordre des classes d'entraînement."""
    return [name for name, target in targets.items() if target.enabled]
