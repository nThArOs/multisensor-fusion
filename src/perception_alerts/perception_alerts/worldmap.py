"""Fond de carte : rues et trottoirs lus dans les visuels plats d'un monde SDF."""
import xml.etree.ElementTree as ET

KINDS = (("avenue", "road"), ("cross", "road"), ("walk", "walk"))


def load_map(world_path):
    """Liste de rectangles {kind, x, y, w, h} (centre et dimensions, en mètres)."""
    shapes = []
    for visual in ET.parse(world_path).getroot().iter("visual"):
        name = visual.get("name", "")
        kind = next((k for prefix, k in KINDS if name.startswith(prefix)), None)
        size = visual.findtext("geometry/box/size")
        if kind is None or size is None:
            continue
        pose = (visual.findtext("pose") or "0 0 0 0 0 0").split()
        width, height = size.split()[:2]
        shapes.append({"kind": kind, "x": float(pose[0]), "y": float(pose[1]),
                       "w": float(width), "h": float(height)})
    # Les trottoirs d'abord : la chaussée se dessine par-dessus.
    return sorted(shapes, key=lambda s: s["kind"] != "walk")
