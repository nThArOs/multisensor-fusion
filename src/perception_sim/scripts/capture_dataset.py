#!/usr/bin/env python3
"""Images annotées depuis des points de vue de drone tirés au hasard.

Suppose lancés le monde de spawn_targets.py et le pont ros_gz (cam/image, cam/boxes). À chaque prise,
la caméra est déplacée, puis on attend une image et ses boîtes au même horodatage de simulation.
Sortie au format YOLO : images/*.jpg, labels/*.txt (classe cx cy l h, normalisés), meta.jsonl, classes.txt.
La classe est le rang de la cible parmi les cibles actives de targets.yaml, dans l'ordre du fichier.

Usage : capture_dataset.py scene.sdf dossier --targets targets.yaml --seed 3 --views 30
"""
import argparse
import json
import math
import pathlib
import random
import subprocess
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray


def stamp(header):
    return header.stamp.sec + 1e-9 * header.stamp.nanosec


def viewpoint(rng, targets):
    """Caméra entre 6 et 30 m de haut, visant le voisinage d'une cible (ou rien, parfois)."""
    if targets and rng.random() < 0.9:
        x, y = rng.choice(targets)
        x, y = x + rng.uniform(-8, 8), y + rng.uniform(-8, 8)
    else:
        x, y = rng.uniform(-20, 110), rng.uniform(-30, 30)
    altitude, distance, around = rng.uniform(6, 30), rng.uniform(4, 35), rng.uniform(-math.pi, math.pi)
    px, py = x - distance * math.cos(around), y - distance * math.sin(around)
    return px, py, altitude, math.atan2(altitude, distance), around


def set_pose(x, y, z, pitch, yaw):
    cp, sp, cy, sy = math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    request = (f'name: "camera_drone", position: {{x: {x}, y: {y}, z: {z}}}, '
               f'orientation: {{w: {cp * cy}, x: {-sp * sy}, y: {sp * cy}, z: {cp * sy}}}')
    subprocess.run(["gz", "service", "-s", "/world/fusion_world/set_pose", "--reqtype",
                    "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
                    "--req", request], check=True, stdout=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world")
    parser.add_argument("output")
    parser.add_argument("--targets", required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--views", type=int, default=30)
    args = parser.parse_args()
    rng = random.Random(args.seed)
    # Seules les cibles posées par spawn_targets.py portent une étiquette.
    spawned = [tuple(map(float, i.findtext("pose").split()[:2]))
               for i in ET.parse(args.world).getroot().find("world").findall("include")
               if i.find("plugin[@filename='gz-sim-label-system']") is not None]
    with open(args.targets, encoding="utf-8") as f:
        targets = yaml.safe_load(f)["targets"]
    enabled = {name: spec for name, spec in targets.items() if spec["enabled"]}
    class_of_label = {spec["label"]: index for index, spec in enumerate(enabled.values())}
    out = pathlib.Path(args.output)
    for sub in ("images", "labels"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    classes, listing = "".join(f"{name}\n" for name in enabled), out / "classes.txt"
    # Ajouter des scènes avec d'autres cibles changerait le sens des indices déjà écrits.
    if listing.exists() and listing.read_text(encoding="utf-8") != classes:
        raise SystemExit(f"{listing} ne correspond pas à {args.targets} : changer de dossier")
    listing.write_text(classes, encoding="utf-8")

    rclpy.init()
    node = rclpy.create_node("capture_dataset")
    images, boxes = {}, {}
    node.create_subscription(Image, "/cam/image", lambda m: images.__setitem__(stamp(m.header), m),
                             qos_profile_sensor_data)
    node.create_subscription(Detection2DArray, "/cam/boxes",
                             lambda m: boxes.__setitem__(stamp(m.header), m), 10)

    def spin_until(ready, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if ready():
                return True
        return False

    if not spin_until(lambda: images and boxes, 180):
        raise SystemExit(f"aucune donnée de la caméra (images {len(images)}, boîtes {len(boxes)})")

    saved, last = 0, max(images)
    for k in range(args.views):
        x, y, z, pitch, yaw = viewpoint(rng, spawned)
        last = max(images, default=last)  # vide si la vue précédente a échoué
        set_pose(x, y, z, pitch, yaw)
        images.clear()
        boxes.clear()
        # Les deux capteurs rendent à 5 Hz : on laisse passer le déplacement avant de retenir.
        fresh = lambda: sorted(t for t in images.keys() & boxes.keys() if t > last + 0.7)
        if not spin_until(fresh, 20):
            print(f"vue {k} : pas de paire image/boîtes, ignorée")
            continue
        t = fresh()[0]
        m = images[t]
        rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        name = f"s{args.seed:04d}_v{k:03d}"
        cv2.imwrite(str(out / "images" / f"{name}.jpg"), rgb[:, :, ::-1])
        lines = []
        for d in boxes[t].detections:
            # Le pont ros_gz met l'étiquette Gazebo dans class_id.
            index = class_of_label.get(int(d.results[0].hypothesis.class_id))
            if index is None:
                continue
            c = d.bbox.center.position
            lines.append(f"{index} {c.x / m.width:.6f} {c.y / m.height:.6f} "
                         f"{d.bbox.size_x / m.width:.6f} {d.bbox.size_y / m.height:.6f}")
        (out / "labels" / f"{name}.txt").write_text("\n".join(lines))
        with open(out / "meta.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps({"name": name, "altitude": z, "range": z / math.sin(pitch),
                                "objects": len(lines)}) + "\n")
        saved += 1
    print(f"{saved} vues enregistrées (graine {args.seed}, {len(spawned)} cibles)")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
