#!/usr/bin/env python3
"""Offline self-test for the front-camera vision module (no ROS needed).

It draws a synthetic front view of a tower and checks that the detector finds
the plate, the four insulators, assigns the correct numbers and estimates the
tower centre within a few centimetres.

Run:  python3 powerline_survey/test/vision_selftest.py
"""

import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "scripts"))

import vision  # noqa: E402

WIDTH, HEIGHT = 640, 480
HFOV = 2.0 * math.pi / 3.0      # the real rpi_cam: 120 degrees
CAMERA_OFFSET = (0.06, 0.0, 0.03)  # forward camera mount in the body frame
DRONE_Z = 1.9                   # search altitude above the power line
INSPECT_Z = 0.40                # inspection altitude below the lowest wire

# tower geometry in the tower frame (see powerline_sim.pylon)
ANCHORS = {
    1: (0.0, +0.60, 1.20),   # top right
    2: (0.0, -0.60, 1.20),   # top left
    3: (0.0, -0.60, 0.90),   # bottom left
    4: (0.0, +0.60, 0.90),   # bottom right
}
COLOURS_BGR = {
    1: (20, 20, 20),      # black
    2: (25, 65, 95),      # brown
    3: (25, 65, 95),      # brown
    4: (20, 20, 205),     # red
}
EXPECTED = {1: "black", 2: "brown", 3: "brown", 4: "red"}


def camera_position(drone, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (drone[0] + CAMERA_OFFSET[0] * c - CAMERA_OFFSET[1] * s,
            drone[1] + CAMERA_OFFSET[0] * s + CAMERA_OFFSET[1] * c,
            drone[2] + CAMERA_OFFSET[2])


def project(point, drone, yaw):
    """World point -> pixel, for a camera that looks along the drone +X axis."""
    px, py, pz = point
    cam = camera_position(drone, yaw)
    dx, dy, dz = px - cam[0], py - cam[1], pz - cam[2]
    c, s = math.cos(-yaw), math.sin(-yaw)
    bx = dx * c - dy * s
    by = dx * s + dy * c
    if bx <= 0.05:
        return None
    camera = vision.CameraModel(WIDTH, HEIGHT, HFOV)
    u = camera.cx + camera.fx * (-by / bx)
    v = camera.cy + camera.fy * (-dz / bx)
    return int(round(u)), int(round(v)), bx


def size_at(distance, camera, metres):
    return max(2, int(round(camera.fx * metres / max(distance, 1e-3))))


def render(pylon, drone=(0.0, 0.0, DRONE_Z), drone_yaw=0.0):
    """Draw a tower standing at *pylon* with its blue plate towards the drone."""
    image = np.full((HEIGHT, WIDTH, 3), (120, 125, 130), dtype=np.uint8)
    camera = vision.CameraModel(WIDTH, HEIGHT, HFOV)

    to_drone = (drone[0] - pylon[0], drone[1] - pylon[1])
    length = math.hypot(*to_drone)
    nx, ny = to_drone[0] / length, to_drone[1] / length
    tower_yaw = math.atan2(ny, nx)

    # tower body first so that the plate is drawn on top of it
    body = project((pylon[0], pylon[1], 0.75), drone, drone_yaw)
    if body:
        top = project((pylon[0], pylon[1], 1.5), drone, drone_yaw)
        bottom = project((pylon[0], pylon[1], 0.0), drone, drone_yaw)
        if top and bottom:
            half = max(3, int(round(camera.fx * 0.10 / max(top[2], 1e-3))))
            cv2.rectangle(image, (body[0] - half, top[1]),
                          (body[0] + half, bottom[1]), (110, 112, 115), -1)

    # insulators, placed with the tower rotation
    c, s = math.cos(tower_yaw), math.sin(tower_yaw)
    for number, (ox, oy, oz) in ANCHORS.items():
        wx = pylon[0] + ox * c - oy * s
        wy = pylon[1] + ox * s + oy * c
        point = project((wx, wy, oz), drone, drone_yaw)
        if point is None:
            continue
        u, v, distance = point
        w = size_at(distance, camera, 0.10)
        h = size_at(distance, camera, 0.15)
        cv2.ellipse(image, (u, v), (max(3, w // 2), max(4, h // 2)), 0, 0, 360,
                    COLOURS_BGR[number], -1)

    # blue plate on the front face, 0.22 m in front of the tower centre
    plate_centre = (pylon[0] + nx * 0.22, pylon[1] + ny * 0.22, 0.6)
    projected = project(plate_centre, drone, drone_yaw)
    assert projected is not None
    u, v, distance = projected
    half = size_at(distance, camera, 0.20) / 2.0
    cv2.rectangle(image, (int(u - half), int(v - half)), (int(u + half), int(v + half)),
                  (230, 55, 10), -1)
    return image


def main():
    failures = []

    camera = vision.CameraModel(WIDTH, HEIGHT, HFOV)
    for pylon in ((2.6, 0.0), (3.2, 0.9), (-2.4, 0.4)):
        # 1) search view: the drone hovers above the ArUco field, 3+ m away
        drone = (0.0, 0.0, DRONE_Z)
        drone_yaw = math.atan2(pylon[1], pylon[0])
        image = render(pylon, drone, drone_yaw)

        plate = vision.detect_blue_plate(image)
        if plate is None:
            failures.append("plate not found for pylon at {}".format(pylon))
            continue

        estimate = vision.plate_to_world(
            plate, camera, (drone[0], drone[1], drone[2], drone_yaw),
            camera_offset=CAMERA_OFFSET)
        if estimate is None:
            failures.append("pylon {}: no position estimate".format(pylon))
            continue
        # the outward normal points from the tower back to the drone
        expected_yaw = drone_yaw + math.pi
        yaw_error = abs(math.atan2(math.sin(estimate[4] - expected_yaw),
                                   math.cos(estimate[4] - expected_yaw)))
        error = math.hypot(estimate[0] - pylon[0], estimate[1] - pylon[1])
        if error > 0.15:
            failures.append("pylon {}: centre error {:.3f} m".format(pylon, error))
        if yaw_error > math.radians(10.0):
            failures.append("pylon {}: normal error {:.1f} deg".format(
                pylon, math.degrees(yaw_error)))

        # 2) inspection view: 2.2 m in front of the plate, low altitude
        radial = math.hypot(pylon[0], pylon[1])
        ux, uy = pylon[0] / radial, pylon[1] / radial
        inspect = (pylon[0] - ux * 2.2, pylon[1] - uy * 2.2, INSPECT_Z)
        inspect_yaw = math.atan2(pylon[1] - inspect[1], pylon[0] - inspect[0])
        inspect_image = render(pylon, inspect, inspect_yaw)
        inspect_plate = vision.detect_blue_plate(inspect_image)
        blobs = vision.detect_insulators(inspect_image)
        found = vision.assign_numbers(inspect_plate, blobs)
        mapping = {item["number"]: item["color"] for item in found}
        if mapping != EXPECTED:
            failures.append("pylon {}: numbers/colours {} != {}".format(pylon, mapping, EXPECTED))

        print("pylon {:>12}: centre error {:.3f} m, normal error {:.1f} deg, "
              "search blobs {}, inspect blobs {}".format(
                  str(pylon), error, math.degrees(yaw_error),
                  len(vision.detect_insulators(image)), len(blobs)))

    fused = vision.fuse_points([(1.0, 2.0), (1.1, 2.1), (0.9, 1.9), (1.05, 2.02)])
    if fused is None or abs(fused[0] - 1.0) > 0.1:
        failures.append("fusion returned {}".format(fused))

    if failures:
        print("FAILED")
        for item in failures:
            print("  - " + item)
        return 1
    print("OK: plate, numbering, colours and centre estimate are correct")
    return 0


if __name__ == "__main__":
    sys.exit(main())
