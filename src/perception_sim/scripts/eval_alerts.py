#!/usr/bin/env python3
"""Compare les alertes d'une patrouille aux voitures réellement placées dans le monde.

Une alerte correspond à la voiture la plus proche à moins de --radius mètres. Plusieurs alertes sur
la même voiture comptent comme doublons. Ne vaut que pour la cible « car ». Les alertes sans position
(pose absente à bord) sont comptées à part et ignorées.

Usage : eval_alerts.py scene.sdf alerts.json [--radius 8]
"""
import argparse
import json
import math
import statistics
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world")
    parser.add_argument("alerts")
    parser.add_argument("--radius", type=float, default=8.0)
    args = parser.parse_args()
    cars = [tuple(map(float, i.findtext("pose").split()[:2]))
            for i in ET.parse(args.world).getroot().find("world").findall("include")
            if i.findtext("name", "").startswith("car_")]
    with open(args.alerts, encoding="utf-8") as f:
        cars_seen = [a for a in json.load(f)["alerts"] if a["target"] == "car"]
    if not cars:
        raise SystemExit(f"aucune voiture « car_ » dans {args.world}")
    alerts = [a for a in cars_seen if a.get("position") is not None]
    if len(alerts) < len(cars_seen):
        print(f"{len(cars_seen) - len(alerts)} alertes sans position, ignorées")
    found, errors, false, duplicates = set(), [], 0, 0
    for alert in alerts:
        distance, index = min((math.dist(alert["position"][:2], c), i) for i, c in enumerate(cars))
        if distance > args.radius:
            false += 1
            continue
        duplicates += index in found
        found.add(index)
        errors.append(distance)
    print(f"{len(alerts)} alertes, {len(found)}/{len(cars)} voitures signalées, "
          f"{false} fausses, {duplicates} doublons")
    if errors:
        print(f"erreur de position : médiane {statistics.median(errors):.1f} m, "
              f"maximum {max(errors):.1f} m")


if __name__ == "__main__":
    main()
