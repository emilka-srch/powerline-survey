"""Command line entry point: build models, ArUco map and a random world."""

import argparse
import os
import random
import sys
import xml.etree.ElementTree as ET

from . import aruco
from . import insulator
from . import pylon
from . import sdf
from . import world


def _package_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.dirname(os.path.dirname(here))


def _write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(text)


def _check_xml(path):
    ET.parse(path)  # raises on malformed XML


def build_models(package_dir):
    written = []

    model = pylon.build()
    folder = os.path.join(package_dir, "models", "pylon")
    _write(os.path.join(folder, "model.sdf"), model.render())
    _write(os.path.join(folder, "model.config"),
           sdf.model_config("pylon", description="Lattice transmission tower, 1.5 m"))
    written.append(folder)

    for color, builder in insulator.models().items():
        folder = os.path.join(package_dir, "models", "insulator_{}".format(color))
        _write(os.path.join(folder, "model.sdf"), builder.render())
        _write(os.path.join(folder, "model.config"),
               sdf.model_config("insulator_{}".format(color),
                                description="Suspended insulator, 0.15 m, {} colour".format(color)))
        written.append(folder)

    for folder in written:
        _check_xml(os.path.join(folder, "model.sdf"))
    return written


def build_map(package_dir, skip_textures=False):
    markers = aruco.marker_layout()
    model_dir = os.path.join(package_dir, "models", "aruco_powerline")
    aruco.write_map(model_dir, markers, skip_textures=skip_textures)
    _check_xml(os.path.join(model_dir, "model.sdf"))

    map_file = os.path.join(package_dir, "maps", "aruco_map.txt")
    _write(map_file, aruco.map_txt(markers))
    return markers, map_file


def build_world(package_dir, seed, half, min_span, max_span):
    layout = world.generate_layout(seed, half=half, min_span=min_span, max_span=max_span)
    text = world.render_world(layout)
    ET.fromstring(text.encode("utf-8"))

    worlds_dir = os.path.join(package_dir, "worlds")
    _write(os.path.join(worlds_dir, "powerline.world"), text)
    world.save_json(os.path.join(worlds_dir, "powerline_reference.json"), world.reference(layout))
    world.save_json(os.path.join(worlds_dir, "powerline_wires.json"), world.wires_only(layout))
    return layout


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=None,
                        help="random seed (default: derived from the current time)")
    parser.add_argument("--half", type=float, default=aruco.MAP_HALF_EXTENT,
                        help="half size of the ArUco map, metres")
    parser.add_argument("--min-span", type=float, default=5.0,
                        help="minimum distance from the first to the last pylon, metres")
    parser.add_argument("--max-span", type=float, default=10.0,
                        help="maximum distance from the first to the last pylon, metres")
    parser.add_argument("--models-only", action="store_true", help="only rebuild the SDF models")
    parser.add_argument("--skip-textures", action="store_true",
                        help="reuse existing marker textures instead of redrawing them")
    parser.add_argument("--package-dir", default=None,
                        help="powerline_gazebo package directory (auto-detected by default)")
    args = parser.parse_args(argv)

    package_dir = args.package_dir or _package_dir()
    seed = args.seed if args.seed is not None else random.SystemRandom().randrange(1, 10 ** 9)

    build_models(package_dir)
    print("[models] pylon + 3 insulator variants written")

    markers, map_file = build_map(package_dir, skip_textures=args.skip_textures)
    print("[map]    {} markers, description: {}".format(len(markers), map_file))

    if args.models_only:
        return 0

    layout = build_world(package_dir, seed, args.half, args.min_span, args.max_span)
    insulators = [u for tower in layout["pylons"] for u in tower["insulators"]]
    colors = sorted({u["color"] for u in insulators})
    print("[world]  seed={} pylons={} insulators={} wires={} colours={}".format(
        seed, len(layout["pylons"]), len(insulators), len(layout["wires"]), ",".join(colors)))
    print("[world]  {}".format(os.path.join(package_dir, "worlds", "powerline.world")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
