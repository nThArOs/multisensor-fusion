"""Profil d'un drone (config/drone.yaml) : les entrées qui existent et le montage des capteurs."""
import math
from dataclasses import dataclass, replace

import yaml

POSE_TYPES = ("pose", "odometry")


@dataclass(frozen=True)
class DroneProfile:
    image_topic: str
    camera_timeout_s: float
    horizontal_fov: float
    camera_xyz: tuple
    camera_rpy: tuple
    camera_info_topic: str = None  # None : capteur absent ou désactivé
    camera_info_timeout_s: float = 5.0
    pose_topic: str = None         # None : capteur absent ou désactivé
    pose_type: str = "pose"
    pose_timeout_s: float = 1.0
    camera_info_required: bool = False  # vrai : aucune position avec un champ de vision supposé
    rangefinder_topic: str = None       # None : capteur absent ou désactivé
    rangefinder_timeout_s: float = 0.5
    rangefinder_xyz: tuple = (0.0, 0.0, 0.0)
    rangefinder_rpy: tuple = (0.0, math.pi / 2, 0.0)  # faisceau (+x du capteur) vers le bas


def _section(data, name, keys):
    """La section, ou None si elle est absente ou porte « enabled: false »."""
    section = data.get(name)
    if section is None:
        return None
    if not isinstance(section, dict):
        raise ValueError(f"{name} : un dictionnaire est attendu")
    unknown = [k for k in section if k not in keys + ("enabled",)]
    if unknown:
        raise ValueError(f"{name} : clé inconnue {', '.join(map(repr, unknown))}")
    enabled = section.get("enabled", True)
    if type(enabled) is not bool:
        raise ValueError(f"{name}.enabled : true ou false attendu")
    return section if enabled else None


def _topic(section, name):
    topic = section.get("topic")
    if not isinstance(topic, str) or not topic:
        raise ValueError(f"{name}.topic : nom de topic attendu")
    return topic


def _positive(section, name, key, default):
    value = section.get(key, default)
    if type(value) not in (int, float) or not 0 < value < float("inf"):
        raise ValueError(f"{name}.{key} : un nombre > 0 attendu, reçu {value!r}")
    return float(value)


def _triple(value, name):
    if not isinstance(value, list) or len(value) != 3 \
            or not all(type(v) in (int, float) for v in value):
        raise ValueError(f"{name} : trois nombres attendus")
    return tuple(float(v) for v in value)


def _mount(section, name, rpy):
    """(xyz, rpy) du capteur dans le repère du porteur."""
    mount = section.get("mount", {})
    if not isinstance(mount, dict) or set(mount) - {"xyz", "rpy"}:
        raise ValueError(f"{name}.mount : {{xyz: [...], rpy: [...]}} attendu")
    return (_triple(mount.get("xyz", [0, 0, 0]), f"{name}.mount.xyz"),
            _triple(mount.get("rpy", list(rpy)), f"{name}.mount.rpy"))


def override_topics(profile, image="", camera_info="", pose="", rangefinder=""):
    """Remplace les topics du profil par ceux donnés (vide : inchangé).

    Un topic donné pour une entrée absente du profil l'active avec ses réglages par défaut.
    """
    topics = {"image_topic": image, "camera_info_topic": camera_info, "pose_topic": pose,
              "rangefinder_topic": rangefinder}
    return replace(profile, **{key: value for key, value in topics.items() if value})


def parse_profile(data):
    """Dictionnaire YAML -> DroneProfile. ValueError si invalide."""
    if not isinstance(data, dict) or set(data) - {"camera", "camera_info", "pose", "rangefinder"}:
        raise ValueError("sections attendues : camera (obligatoire), camera_info, pose, "
                         "rangefinder")
    camera = _section(data, "camera", ("topic", "horizontal_fov", "timeout_s", "mount"))
    if camera is None:
        raise ValueError("camera : entrée obligatoire")
    xyz, rpy = _mount(camera, "camera", (0, 0, 0))
    values = {
        "image_topic": _topic(camera, "camera"),
        "camera_timeout_s": _positive(camera, "camera", "timeout_s", 3.0),
        "horizontal_fov": _positive(camera, "camera", "horizontal_fov", 1.2),
        "camera_xyz": xyz,
        "camera_rpy": rpy,
    }
    info = _section(data, "camera_info", ("topic", "timeout_s", "required"))
    if info is not None:
        required = info.get("required", False)
        if type(required) is not bool:
            raise ValueError("camera_info.required : true ou false attendu")
        values["camera_info_required"] = required
        values["camera_info_topic"] = _topic(info, "camera_info")
        values["camera_info_timeout_s"] = _positive(info, "camera_info", "timeout_s", 5.0)
    pose = _section(data, "pose", ("topic", "type", "timeout_s"))
    if pose is not None:
        kind = pose.get("type", "pose")
        if kind not in POSE_TYPES:
            raise ValueError(f"pose.type : 'pose' ou 'odometry' attendu, reçu {kind!r}")
        values.update(pose_topic=_topic(pose, "pose"), pose_type=kind,
                      pose_timeout_s=_positive(pose, "pose", "timeout_s", 1.0))
    enabled = _section(data, "rangefinder", ("topic", "timeout_s", "mount")) is not None
    rangefinder = data.get("rangefinder")
    if rangefinder is not None:
        # Montage et délai lus même désactivé : rangefinder_topic:= l'active au lancement, et le
        # montage mesuré ne doit pas être remplacé en silence par celui par défaut.
        xyz, rpy = _mount(rangefinder, "rangefinder", DroneProfile.rangefinder_rpy)
        values.update(rangefinder_timeout_s=_positive(rangefinder, "rangefinder", "timeout_s", 0.5),
                      rangefinder_xyz=xyz, rangefinder_rpy=rpy)
        if enabled:
            values["rangefinder_topic"] = _topic(rangefinder, "rangefinder")
    return DroneProfile(**values)


def load_profile(path):
    try:
        with open(path, encoding="utf-8") as f:
            return parse_profile(yaml.safe_load(f))
    except yaml.YAMLError as error:
        raise ValueError(f"{path} : YAML illisible ({error})") from error
