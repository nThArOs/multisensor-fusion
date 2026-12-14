#!/usr/bin/env python3
"""Monde « drone d'observation » : la ville, avec les cibles de targets.yaml placées au hasard.

À partir de worlds/city_world.sdf, retire le porteur, les cibles mobiles, les véhicules fixes et
les modèles des cibles actives (aucun exemplaire ne doit rester sans étiquette), puis ajoute des
cibles tirées au sort (modèle, place, cap) et une caméra déplaçable avec son annotateur de boîtes
englobantes. La même graine et le même targets.yaml redonnent la même scène.

Usage : spawn_targets.py ville.sdf sortie.sdf --targets targets.yaml --seed 3
"""
import argparse
import math
import random
import xml.etree.ElementTree as ET

import yaml

FUEL = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"
# Bandes de placement : (axe, position transversale, début, fin). Voir les visuels du sol :
# avenue |y| < 8 et trottoirs jusqu'à 12 ; rues x = 40 et 56 (± 4), trottoirs jusqu'à ± 6.
STRIPS = {
    "road": [("x", -4.0, -20.0, 110.0), ("x", 4.0, -20.0, 110.0),
             ("y", 38.0, -40.0, 40.0), ("y", 42.0, -40.0, 40.0),
             ("y", 54.0, -40.0, 40.0), ("y", 58.0, -40.0, 40.0),
             ("x", -10.5, -20.0, 30.0), ("x", 10.5, -20.0, 30.0)],  # stationnement
    "sidewalk": [("x", -8.8, -20.0, 110.0), ("x", 8.8, -20.0, 110.0),
                 ("y", 35.0, -40.0, 40.0), ("y", 45.0, -40.0, 40.0),
                 ("y", 51.0, -40.0, 40.0), ("y", 61.0, -40.0, 40.0)],
    "verge": [("x", -13.0, -20.0, 110.0), ("x", 13.0, -20.0, 110.0),
              ("y", 33.0, -40.0, 40.0), ("y", 48.0, -40.0, 40.0), ("y", 63.0, -40.0, 40.0)],
}
# Obstacles du décor conservé : rayon pour le mobilier, demi-emprise (x, y) pour les bâtiments.
FURNITURE_RADIUS_M = {"Lamp Post": 2.0, "Oak tree": 2.5}
BUILDING_HALF_M = (9.0, 7.0)
CAMERA = """
<model name="camera_drone">
  <static>true</static><pose>0 0 20 0 0.6 0</pose>
  <link name="link">
    <sensor name="rgb" type="camera">
      <topic>cam/image</topic><update_rate>5</update_rate><always_on>true</always_on>
      <camera><horizontal_fov>1.2</horizontal_fov>
        <image><width>1280</width><height>720</height></image>
        <clip><near>0.5</near><far>300</far></clip></camera>
    </sensor>
    <sensor name="boxes" type="boundingbox_camera">
      <topic>cam/boxes</topic><update_rate>5</update_rate><always_on>true</always_on>
      <camera><box_type>2d</box_type><horizontal_fov>1.2</horizontal_fov>
        <image><width>1280</width><height>720</height></image>
        <clip><near>0.5</near><far>300</far></clip></camera>
    </sensor>
  </link>
</model>
"""


def model_name(include):
    return include.findtext("uri", "").strip().rsplit("/models/", 1)[-1]


def allowed(placement, x, y):
    """Refuse la chaussée hors « road », et garde trottoir et accotement chacun chez soi."""
    if placement == "road":
        return True
    asphalt = abs(y) < 8 or 36 < x < 44 or 52 < x < 60
    paved = abs(y) < 12 or 34 < x < 46 or 50 < x < 62
    return paved and not asphalt if placement == "sidewalk" else not paved


def blocked(placement, x, y, obstacles):
    for name, ox, oy in obstacles:
        if name in FURNITURE_RADIUS_M:
            if math.hypot(x - ox, y - oy) < FURNITURE_RADIUS_M[name]:
                return True
        elif (placement != "road" and abs(x - ox) < BUILDING_HALF_M[0]
              and abs(y - oy) < BUILDING_HALF_M[1]):
            return True
    return False


def place(rng, targets, obstacles):
    """Tire les instances de chaque cible sur ses bandes, sans chevauchement."""
    placed = []
    for target, spec in targets.items():
        sim = spec["sim"]
        count, done = rng.randint(*sim["count"]), 0
        for _ in range(2000):
            if done == count:
                break
            axis, offset, start, end = rng.choice(STRIPS[sim["placement"]])
            jitter = 0.8 if sim["placement"] == "road" else 0.4
            along, across = rng.uniform(start, end), offset + rng.uniform(-jitter, jitter)
            x, y = (along, across) if axis == "x" else (across, along)
            if not allowed(sim["placement"], x, y) or blocked(sim["placement"], x, y, obstacles):
                continue
            if any(math.hypot(x - p["x"], y - p["y"]) < (sim["min_gap_m"] + p["gap"]) / 2
                   for p in placed):
                continue
            if sim["placement"] == "road":  # dans le sens de la voie, à peu près
                yaw = ((0.0 if axis == "x" else math.pi / 2) + rng.choice((0.0, math.pi))
                       + rng.gauss(0, 0.12))
            else:
                yaw = rng.uniform(-math.pi, math.pi)
            placed.append({"name": f"{target}_{done}", "target": target, "label": spec["label"],
                           "model": rng.choice(sim["models"]), "gap": sim["min_gap_m"],
                           "x": x, "y": y, "yaw": yaw})
            done += 1
        if done < count:
            print(f"attention : {done}/{count} « {target} » seulement, plus de place")
    return placed


def build(source, destination, targets, seed):
    rng = random.Random(seed)
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    enabled = {name: spec for name, spec in targets.items() if spec["enabled"]}
    models = {model.lower() for spec in enabled.values() for model in spec["sim"]["models"]}
    for element in list(world):
        name = element.get("name") or element.findtext("name") or ""
        if element.tag in ("model", "include") and (
                name.startswith(("ego", "target_", "reflector", "parked_"))
                or (element.tag == "include" and model_name(element).lower() in models)):
            world.remove(element)

    # L'éclairage change d'une scène à l'autre, pour que le détecteur ne l'apprenne pas.
    sun = world.find("light[@name='sun']")
    if sun is not None:
        level = rng.uniform(0.5, 1.0)
        sun.find("diffuse").text = f"{level} {level} {level * rng.uniform(0.85, 1.0)} 1"
        direction = sun.find("direction")
        if direction is not None:
            direction.text = f"{rng.uniform(-0.7, 0.7)} {rng.uniform(-0.7, 0.7)} -1"

    obstacles = [(model_name(i), *map(float, i.findtext("pose").split()[:2]))
                 for i in world.findall("include")]
    instances = place(rng, enabled, obstacles)
    for instance in instances:
        include = ET.SubElement(world, "include")
        ET.SubElement(include, "uri").text = FUEL + instance["model"]
        ET.SubElement(include, "name").text = instance["name"]
        ET.SubElement(include, "pose").text = (
            f"{instance['x']} {instance['y']} 0 0 0 {instance['yaw']}")
        ET.SubElement(include, "static").text = "true"
        label = ET.SubElement(include, "plugin", filename="gz-sim-label-system",
                              name="gz::sim::systems::Label")
        ET.SubElement(label, "label").text = str(instance["label"])
    world.append(ET.fromstring(CAMERA))
    tree.write(destination)
    return instances


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("destination")
    parser.add_argument("--targets", required=True)
    parser.add_argument("--seed", type=int, required=True)
    args = parser.parse_args()
    with open(args.targets, encoding="utf-8") as f:
        targets = yaml.safe_load(f)["targets"]
    instances = build(args.source, args.destination, targets, args.seed)
    counts = ", ".join(f"{sum(i['target'] == name for i in instances)} {name}"
                       for name, spec in targets.items() if spec["enabled"])
    print(f"cibles : {counts} (graine {args.seed}) -> {args.destination}")


if __name__ == "__main__":
    main()
