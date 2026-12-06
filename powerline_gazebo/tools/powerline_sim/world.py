"""Random power line world: towers, insulators, wires, reference description."""

import json
import math
import random
import textwrap

from . import aruco
from . import geometry as g
from . import insulator
from . import pylon
from . import sdf

COLORS = ("black", "brown", "red")
DEFAULT_HALF = aruco.MAP_HALF_EXTENT
DEFAULT_SPACING = aruco.MARKER_GRID
CLEARANCE = 0.80          # keep every tower this far from the map border
ORIGIN_CLEARANCE = 1.60   # точка взлёта/посадки должна быть свободна
INSPECT_REACH = 2.50      # survey approach distance (2.2 m) plus a margin
ROUTE_MARGIN = 0.30       # inspection point must stay inside the ArUco map
INSULATOR_LENGTH = 0.15
SAG_RATIO = 0.02          # wire sag as a fraction of the span length


def generate_layout(seed, half=DEFAULT_HALF, min_span=5.0, max_span=10.0):
    rng = random.Random(seed)
    if max_span > 2 * (half - CLEARANCE):
        max_span = 2 * (half - CLEARANCE)
    tries = 0
    while True:
        tries += 1
        if tries > 5000:
            raise RuntimeError("could not sample a valid power line layout")
        theta = rng.uniform(-math.pi, math.pi)
        length = rng.uniform(min_span, max_span)
        side = rng.choice((-1.0, 1.0))
        phi = theta + side * math.pi / 2.0
        offset = rng.uniform(0.8, 1.8)
        centre = (offset * math.cos(phi), offset * math.sin(phi))
        direction = (math.cos(theta), math.sin(theta))
        points = [
            (centre[0] - direction[0] * length / 2.0, centre[1] - direction[1] * length / 2.0),
        ]
        points.append(points[0])
        points.append((centre[0] + direction[0] * length / 2.0, centre[1] + direction[1] * length / 2.0))
        first_gap = rng.uniform(1.6, length - 1.6)
        points[1] = (points[0][0] + direction[0] * first_gap,
                     points[0][1] + direction[1] * first_gap)
        inside = all(abs(x) <= half - CLEARANCE and abs(y) <= half - CLEARANCE
                     for x, y in points)
        origin_free = all(math.hypot(x, y) >= ORIGIN_CLEARANCE for x, y in points)
        # Пластина смотрит против направления линии, поэтому осмотр идёт
        # в точку tower - direction * reach.  Она тоже должна лежать на
        # карте, иначе дрон потеряет ArUco во время осмотра.
        route_inside = all(
            abs(x - direction[0] * INSPECT_REACH) <= half - ROUTE_MARGIN and
            abs(y - direction[1] * INSPECT_REACH) <= half - ROUTE_MARGIN
            for x, y in points)
        if inside and origin_free and route_inside:
            break

    base_yaw = theta + math.pi  # front (blue plate) faces the approach side
    pylons = []
    for index, (x, y) in enumerate(points):
        yaw = g.wrap_angle(base_yaw + rng.uniform(-0.05, 0.05))
        attached = []
        for number in (1, 2, 3, 4):
            local = pylon.INSULATOR_ANCHORS[number]
            anchor = _transform(local, (x, y), yaw)
            attached.append({
                "number": number,
                "anchor": anchor,
                "bottom": (anchor[0], anchor[1], anchor[2] - INSULATOR_LENGTH),
            })
        pylons.append({
            "id": index,
            "x": round(x, 4),
            "y": round(y, 4),
            "yaw": round(yaw, 6),
            "front": [round(math.cos(yaw), 6), round(math.sin(yaw), 6)],
            "insulators": attached,
        })

    colors = list(COLORS) + [rng.choice(COLORS) for _ in range(9)]
    rng.shuffle(colors)
    slot = 0
    for tower in pylons:
        for unit in tower["insulators"]:
            color = colors[slot]
            slot += 1
            unit["color"] = color
            unit["state"] = insulator.STATES[color]

    wires = []
    for index in range(len(pylons) - 1):
        for number in (1, 2, 3, 4):
            start = _unit(pylons[index], number)["bottom"]
            end = _unit(pylons[index + 1], number)["bottom"]
            points_3d = _wire_points(start, end)
            wires.append({
                "from_pylon": pylons[index]["id"],
                "to_pylon": pylons[index + 1]["id"],
                "number": number,
                "points": [[round(v, 5) for v in point] for point in points_3d],
            })

    return {
        "seed": seed,
        "map": {
            "half_extent": half,
            "spacing": DEFAULT_SPACING,
            "marker_length": aruco.MARKER_LENGTH,
            "marker_box": aruco.MARKER_BOX,
            "dictionary": aruco.MARKER_DICT_NAME,
        },
        "pylons": pylons,
        "wires": wires,
    }


def _unit(tower, number):
    for unit in tower["insulators"]:
        if unit["number"] == number:
            return unit
    raise KeyError(number)


def _transform(local, xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        xy[0] + local[0] * c - local[1] * s,
        xy[1] + local[0] * s + local[1] * c,
        local[2],
    )


def _wire_points(start, end, segments=10):
    span = math.hypot(end[0] - start[0], end[1] - start[1])
    sag = SAG_RATIO * span
    points = []
    for index in range(segments + 1):
        t = index / float(segments)
        z = start[2] + (end[2] - start[2]) * t - sag * 4.0 * t * (1.0 - t)
        points.append((start[0] + (end[0] - start[0]) * t,
                       start[1] + (end[1] - start[1]) * t,
                       z))
    return points


def render_world(layout, name="powerline"):
    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<sdf version="1.6">',
        '  <world name="{}">'.format(name),
        '',
        '    <include><uri>model://sun</uri></include>',
        '    <include><uri>model://ground_plane</uri></include>',
        '',
        '    <!-- Extended ArUco map: one textured tile per marker -->',
        '    <include>',
        '      <uri>model://aruco_powerline</uri>',
        '      <name>aruco_powerline</name>',
        '      <pose>0 0 0 0 0 0</pose>',
        '    </include>',
        '',
    ]

    for tower in layout["pylons"]:
        parts.extend([
            '    <!-- pylon {} -->'.format(tower["id"]),
            '    <include>',
            '      <uri>model://pylon</uri>',
            '      <name>pylon_{}</name>'.format(tower["id"]),
            '      <pose>{} {} 0 0 0 {}</pose>'.format(
                g.fmt(tower["x"]), g.fmt(tower["y"]), g.fmt(tower["yaw"])),
            '    </include>',
        ])
        for unit in tower["insulators"]:
            parts.extend([
                '    <include>',
                '      <uri>model://insulator_{}</uri>'.format(unit["color"]),
                '      <name>insulator_{}_{}</name>'.format(tower["id"], unit["number"]),
                '      <pose>{} {} {} 0 0 {}</pose>'.format(
                    g.fmt(unit["anchor"][0]), g.fmt(unit["anchor"][1]),
                    g.fmt(unit["anchor"][2]), g.fmt(tower["yaw"])),
                '    </include>',
            ])

    for index in range(len(layout["pylons"]) - 1):
        builder = sdf.ModelBuilder("wire_span_{}".format(index))
        for number in (1, 2, 3, 4):
            points = [w for w in layout["wires"]
                      if w["from_pylon"] == index and w["number"] == number][0]["points"]
            for a, b in zip(points[:-1], points[1:]):
                builder.bar(tuple(a), tuple(b), 0.024, "wire")
        parts.append('    <!-- four wires between pylon {} and pylon {} -->'.format(index, index + 1))
        parts.append(textwrap.indent(builder.render(declaration=False).rstrip(), "    "))

    parts.extend([
        '',
        '    <physics name="default_physics" default="0" type="ode">',
        '      <gravity>0 0 -9.8066</gravity>',
        '      <ode>',
        '        <solver><type>quick</type><iters>10</iters><sor>1.3</sor></solver>',
        '        <constraints>',
        '          <cfm>0</cfm><erp>0.2</erp>',
        '          <contact_max_correcting_vel>100</contact_max_correcting_vel>',
        '          <contact_surface_layer>0.001</contact_surface_layer>',
        '        </constraints>',
        '      </ode>',
        '      <max_step_size>0.004</max_step_size>',
        '      <real_time_factor>1</real_time_factor>',
        '      <real_time_update_rate>250</real_time_update_rate>',
        '    </physics>',
        '',
        '    <scene>',
        '      <ambient>0.75 0.75 0.75 1</ambient>',
        '      <background>0.80 0.88 0.98 1</background>',
        '      <shadows>true</shadows>',
        '      <grid>false</grid>',
        '      <origin_visual>false</origin_visual>',
        '    </scene>',
        '  </world>',
        '</sdf>',
        '',
    ])
    return "\n".join(parts)


def reference(layout):
    """Reference description of the world.  Never read by the survey node."""
    towers = []
    for tower in layout["pylons"]:
        towers.append({
            "id": tower["id"],
            "name": "pylon_{}".format(tower["id"]),
            "x": tower["x"],
            "y": tower["y"],
            "yaw": tower["yaw"],
            "front": tower["front"],
            "insulators": [
                {
                    "number": unit["number"],
                    "color": unit["color"],
                    "state": unit["state"],
                    "x": round(unit["anchor"][0], 5),
                    "y": round(unit["anchor"][1], 5),
                    "z": round(unit["anchor"][2], 5),
                }
                for unit in tower["insulators"]
            ],
        })
    return {
        "seed": layout["seed"],
        "map": layout["map"],
        "pylons": towers,
        "wires": layout["wires"],
    }


def wires_only(layout):
    """Geometry the web app is allowed to draw (no detected data)."""
    return {
        "map": layout["map"],
        "wires": layout["wires"],
    }


def save_json(path, payload):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
