#!/usr/bin/env python3
"""Validate the generated world against every geometric constraint of the task.

Run it after ``make world``:  python3 powerline_gazebo/tools/selftest.py
"""

import json
import math
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.dirname(HERE)

FAILS = []


def check(condition, message):
    if not condition:
        FAILS.append(message)


def main():
    reference_path = os.path.join(PACKAGE, "worlds", "powerline_reference.json")
    world_path = os.path.join(PACKAGE, "worlds", "powerline.world")
    map_path = os.path.join(PACKAGE, "maps", "aruco_map.txt")

    with open(reference_path, encoding="utf-8") as handle:
        ref = json.load(handle)
    world = ET.parse(world_path).getroot()
    world_text = open(world_path, encoding="utf-8").read()

    pylons = ref["pylons"]
    check(len(pylons) == 3, "expected 3 pylons, got {}".format(len(pylons)))

    total = math.dist((pylons[0]["x"], pylons[0]["y"]),
                      (pylons[-1]["x"], pylons[-1]["y"]))
    check(5.0 - 1e-6 <= total <= 10.0 + 1e-6,
          "first-to-last distance is {:.2f} m, must be 5..10 m".format(total))
    for a, b in zip(pylons[:-1], pylons[1:]):
        gap = math.dist((a["x"], a["y"]), (b["x"], b["y"]))
        check(gap >= 1.0 - 1e-6, "gap {:.2f} m is smaller than 1 m".format(gap))

    for tower in pylons:
        check(math.hypot(tower["x"], tower["y"]) >= 1.6 - 1e-6,
              "pylon {} is too close to the takeoff point".format(tower["id"]))

    half = ref["map"]["half_extent"]
    for tower in pylons:
        check(abs(tower["x"]) + 0.6 <= half + 1e-6 and abs(tower["y"]) + 0.6 <= half + 1e-6,
              "pylon {} does not fit into the ArUco map".format(tower["id"]))

    colors = {"black": "ok", "brown": "wear", "red": "defect"}
    seen_colors = set()
    insulators = []
    for tower in pylons:
        numbers = sorted(unit["number"] for unit in tower["insulators"])
        check(numbers == [1, 2, 3, 4],
              "pylon {} has insulator numbers {}".format(tower["id"], numbers))
        for unit in tower["insulators"]:
            insulators.append(unit)
            check(unit["color"] in colors, "unknown colour {}".format(unit["color"]))
            check(unit["state"] == colors.get(unit["color"]),
                  "state does not match colour for {}".format(unit))
            seen_colors.add(unit["color"])
    check(len(insulators) == 12, "expected 12 insulators, got {}".format(len(insulators)))
    check(seen_colors == set(colors), "not all three colours are present: {}".format(seen_colors))

    wires = ref["wires"]
    check(len(wires) == 8, "expected 8 wire sections, got {}".format(len(wires)))
    for index in range(len(pylons) - 1):
        for number in (1, 2, 3, 4):
            matches = [w for w in wires
                       if w["from_pylon"] == pylons[index]["id"] and w["number"] == number]
            check(len(matches) == 1, "wire {} between pylons {} and {} is missing".format(
                number, index, index + 1))
            if not matches:
                continue
            start = matches[0]["points"][0]
            end = matches[0]["points"][-1]
            unit = [u for u in pylons[index]["insulators"] if u["number"] == number][0]
            expected = (unit["x"], unit["y"], unit["z"] - 0.15)
            check(math.dist(start, expected) < 1e-3,
                  "wire {} does not start at the insulator bottom".format(number))
            check(abs(end[2] - expected[2]) < 1e-3, "wire {} has an unexpected end height".format(number))

    # marker map and world marker model must agree
    markers = {}
    with open(map_path, encoding="utf-8") as handle:
        for line in handle:
            if not line.strip() or line.startswith("#"):
                continue
            parts = line.split()
            markers[int(parts[0])] = (float(parts[2]), float(parts[3]), float(parts[1]))
    check(len(markers) == 225, "expected 225 markers, got {}".format(len(markers)))

    model_sdf = ET.parse(os.path.join(PACKAGE, "models", "aruco_powerline", "model.sdf")).getroot()
    visuals = model_sdf.findall("model/link/visual")
    check(len(visuals) == len(markers), "marker model has {} visuals but map has {} markers".format(
        len(visuals), len(markers)))
    for visual in visuals:
        marker_id = int(visual.get("name").split("_")[-1])
        pose = [float(v) for v in visual.find("pose").text.split()]
        check(marker_id in markers, "marker {} is missing in map.txt".format(marker_id))
        if marker_id in markers:
            expected = markers[marker_id]
            check(math.dist(pose[:2], expected[:2]) < 1e-6,
                  "marker {} position differs between world and map.txt".format(marker_id))
            check(abs(pose[2] * 2.0 - 0.003) < 1e-6 or pose[2] < 0.01,
                  "marker {} has an unexpected height".format(marker_id))

    check(world.find("world") is not None, "world SDF has no <world> element")
    check(world_text.count("<uri>model://pylon</uri>") == 3, "world must include 3 pylons")
    check(world_text.count("model://insulator_") == 12, "world must include 12 insulators")

    if FAILS:
        print("FAILED ({} problems)".format(len(FAILS)))
        for problem in FAILS:
            print("  - " + problem)
        return 1

    print("OK: 3 pylons, {} m total span, 12 insulators, 8 wire runs, {} markers".format(
        round(total, 2), len(markers)))
    print("    colours: " + ", ".join(sorted(seen_colors)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
